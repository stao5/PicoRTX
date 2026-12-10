/**
 * Sean Tao (sjt222@cornell.edu)
 * Sam Hunter (sah392@cornell.edu)
 * Michael Grillo (mjg397@cornell.edu)
 *
 * This code is for the host pico, which displays the finalized results to the
 * screen
 *
 * HARDWARE CONNECTIONS
 *
 *
 * RESOURCES USED
 * - lwIP (cyw43 WiFi chip)
 *
 */

// Include the DVI grahics library developed by RPi and Bruce Land
// (bruce.land@cornell.edu)
#include "DVI/DVIinit_320x240x24.h"

// Our header for making WiFi connection
#include "WiFi/connect.h"

// Include hardware libraries
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "hardware/vreg.h"
#include "pico/sem.h"

// Include Pico libraries
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/util/queue.h"

// LWIP libraries
#include "lwip/netbuf.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"

// Include standard libraries
#include <math.h>
#include <stdio.h>
#include <string.h>

// Include protothreads
#include "pt_cornell_rp2040_v1_4.h"

// -------------------------------------------------------------
//                    Macros and Custom Types
// -------------------------------------------------------------

#define TIME_5S_US 5000000
#define TIME_500MS_US 500000

#define MAX_WORKERS 4
#define TYPE_JOB 1

#define STATE_UPDATE_US 10000
#define STATE_DT (STATE_UPDATE_US / 1000000.0f)
#define LEFT_ENC_INC 0.01f
#define RIGHT_ENC_INC 0.05f

#define DEFAULT_LIGHT 0.2f
#define DEFAULT_REFLECT 0.3f
#define DEFAULT_SPECULAR 1u

#define LEFT_ENC_UPPER (int32_t)(1.0f / LEFT_ENC_INC)
#define LEFT_ENC_LOWER (int32_t)(0.0f / LEFT_ENC_INC)
#define LEFT_ENC_DEFAULT (DEFAULT_LIGHT / LEFT_ENC_INC)

#define RIGHT_ENC_UPPER_SPEC 15
#define RIGHT_ENC_LOWER_SPEC 0
#define RIGHT_ENC_DEFAULT_SPEC 0

#define RIGHT_ENC_UPPER_REF (int32_t)(1.0f / RIGHT_ENC_INC)
#define RIGHT_ENC_LOWER_REF (int32_t)(0.0f / RIGHT_ENC_INC)
#define RIGHT_ENC_DEFAULT_REF (DEFAULT_REFLECT / RIGHT_ENC_INC)

#define MOVEMENT_SPEED 1.0f
#define ROTATION_SPEED 0.75f

#define JOYSTICK_DEADZONE 0.05f
#define DEBOUNCE_US 50000
#define DEBOUNCE_SW_US 500000

// =============
// WIFI Macros
// =============

// Destination port and IP address
#define UDP_PORT 1234
#define BROADCAST_TARGET "255.255.255.255"
#define BEACON_TARGET "172.20.10.1"

// Maximum length of our message
#define BEACON_MSG_LEN_MAX 127

#define RENDER_WIDTH 320
#define RENDER_HEIGHT 240

#define PIXEL_BYTES 4
#define ROW_BYTES (RENDER_WIDTH * PIXEL_BYTES)

#define RENDER_HEADER_BYTES 2
#define RENDER_DATA_BYTES ROW_BYTES
#define RENDER_PACKET_BYTES (RENDER_HEADER_BYTES + RENDER_DATA_BYTES)
#define PACKETS_PER_FRAME RENDER_HEIGHT

#define FRAME_TIMEOUT_US 500000
#define TIMEOUT_CHECK_US 1000

// =============
// HW Macros
// =============

// ADC setup
#define ADC_PIN0 26
#define ADC_PIN1 27
#define ADC_PIN2 28

#define ADC_MUX_RX 0
#define ADC_MUX_RY 1
#define ADC_MUX_LY 2

// GPIOs
#define GPIO_LSW 5
#define GPIO_LB 6
#define GPIO_LA 7
#define GPIO_RB 20
#define GPIO_RA 21
#define GPIO_RSW 22

// -------------------------------------------------------------
//                           Globals
// -------------------------------------------------------------

// ===================
// WiFi GLOBALS
// ===================

// Protocol control block for UDP receive connection
static struct udp_pcb *udp_rx_pcb;

// Semaphore for signaling a new received message
semaphore_t new_frame;

// received udp message type
typedef struct {
  ip_addr_t from; // sender's IP address
  u16_t port;     // sender's port
  uint16_t len;
  char data[BEACON_MSG_LEN_MAX];
  // later: packet type (startup vs. general), ...
} udp_msg_t;

queue_t rx_queue; // in main: queue_init(&rx_queue, sizeof(udp_msg_t), 8);

ip_addr_t seen_ip_addrs[MAX_WORKERS];
bool active_workers[MAX_WORKERS];
uint8_t tot_workers = 0;

// =====================
// RTX and state globals
// =====================

// Point type
typedef struct Point3_t {
  float x;
  float y;
  float z;
} Point3;

// System state struct
typedef struct {
  Point3 camera_loc;
  float yaw;
  float pitch;
  float ambient_light;
  float reflect;
  int specular;
} syst_state_t;

// packets to pico for data
typedef struct __attribute__((packed)) {
  uint8_t frame_id; // what frame is it rendering
  uint8_t type;     // type = 1, active job
  uint8_t start;
  uint8_t stride;
  float x, y, z;    // camera position
  float yaw, pitch; // rotation
  float ambient_light;
  float reflect;
  int specular;
} frame_msg_t;

// State calculation globals
static volatile int32_t left_encoder_count = LEFT_ENC_DEFAULT;
static volatile int32_t right_encoder_count_ref = RIGHT_ENC_DEFAULT_REF;
static volatile int32_t right_encoder_count_spec = RIGHT_ENC_DEFAULT_SPEC;
static volatile bool target_yaw = true;
static volatile bool target_ref = true;
static syst_state_t global_state;

// Frame management global variables
// Worker discovery status
static bool discovering_workers = true;

// Frame status
static bool frame_in_progress = false;

// Number of unique rows received
static uint16_t packets_received = 0;

// Frame timing
static uint32_t frame_start_time = 0;
static uint32_t frame_end_time = 0;

// Frame ID tracking
uint8_t frame_id = 0;

// Track which rows have been received
static bool row_received[RENDER_HEIGHT] = {0};

// -------------------------------------------------------------
//                       ISRs and Callbacks
// -------------------------------------------------------------

static void finish_frame_locked(void) {

  // Prevent finishing the same frame twice
  if (!frame_in_progress)
    return;

  frame_in_progress = false;

  frame_end_time = time_us_32();

  // Signal that another frame can begin
  sem_release(&new_frame);
}

static void process_render_packet(struct pbuf *p) {

  // Ignore packets outside of an active frame
  if (!frame_in_progress)
    return;

  // Check if the frame has timed out
  if (time_us_32() - frame_start_time >= FRAME_TIMEOUT_US) {
    finish_frame_locked();
    return;
  }

  // Validate packet length
  if (p->tot_len != RENDER_PACKET_BYTES)
    return;

  // Extract frame ID
  uint8_t received_frame_id;

  if (pbuf_copy_partial(p, &received_frame_id, 1, 0) != 1)
    return;

  // Reject packets from incorrect frames
  if (received_frame_id != frame_id)
    return;

  // Extract row number
  uint8_t row;

  if (pbuf_copy_partial(p, &row, 1, 1) != 1)
    return;

  // Validate row number
  if (row >= RENDER_HEIGHT)
    return;

  // Ignore duplicate rows
  if (row_received[row])
    return;

  // Copy the pixel data directly into the framebuffer
  uint16_t copied = pbuf_copy_partial(p, &framebuf[row * FB_W], ROW_BYTES,
                                      RENDER_HEADER_BYTES);

  // Verify successful copy
  if (copied != ROW_BYTES)
    return;

  // Record received row
  row_received[row] = true;

  packets_received++;

  // Check for complete frame
  if (packets_received == PACKETS_PER_FRAME) {
    finish_frame_locked();
  }
}

// WiFi Callback if we receive a message
// eventually need to modify between startup packets and general packets
static void udpecho_raw_recv(void *arg, struct udp_pcb *upcb, struct pbuf *p,
                             const ip_addr_t *addr, u16_t port) {
  LWIP_UNUSED_ARG(arg);
  LWIP_UNUSED_ARG(upcb);

  if (p == NULL)
    return;

  if (discovering_workers) {

    // =========================
    // Worker discovery
    // =========================

    udp_msg_t msg;

    uint16_t len = p->tot_len;

    if (len > BEACON_MSG_LEN_MAX - 1)
      len = BEACON_MSG_LEN_MAX - 1;

    msg.len = len;

    pbuf_copy_partial(p, msg.data, len, 0);

    msg.data[len] = '\0';
    msg.from = *addr;
    msg.port = port;

    queue_try_add(&rx_queue, &msg);

  } else {

    // =========================
    // Rendering results
    // =========================

    // Confirm sender is a registered worker
    for (int i = 0; i < tot_workers; i++) {

      if (active_workers[i] && ip_addr_eq(addr, &seen_ip_addrs[i])) {

        process_render_packet(p);
        break;
      }
    }
  }

  pbuf_free(p);
}

// Define the recv callback
void udpecho_raw_init(void) {
  err_t err = ERR_MEM;

  // lwIP calls only between begin/end, so WiFi background work can't run
  // in the middle of them
  cyw43_arch_lwip_begin();

  // Initialize the RX protocol control block
  udp_rx_pcb = udp_new_ip_type(IPADDR_TYPE_ANY);

  // Make certain that the pcb has initialized
  if (udp_rx_pcb != NULL) {
    // Bind this PCB to our assigned IP, and our chosen port. Received messages
    // to this port will be directed to our bound protocol control block.
    err = udp_bind(udp_rx_pcb, netif_ip_addr4(netif_default), UDP_PORT);
    // If the bind worked, set up the receive callback function
    if (err == ERR_OK)
      udp_recv(udp_rx_pcb, udpecho_raw_recv, NULL);
  }

  cyw43_arch_lwip_end();

  // Report problems after releasing the lock
  if (udp_rx_pcb == NULL)
    printf("udp_rx_pcb error\n");
  else if (err != ERR_OK)
    printf("bind error\n");
}

// GPIO ISRs
// The SDK's GPIO handler checks and acknowledges each pin's events, then calls
// gpio_callback once per pin that fired, so these only do the pin's own work.
static void gpio_lsw_isr(void) {
  static uint32_t last_time = 0;
  uint32_t now = time_us_32();

  if (now - last_time < DEBOUNCE_SW_US)
    return;

  last_time = now;

  // Toggle rotation target
  target_yaw = !target_yaw;
}

static void gpio_la_isr(void) {
  static uint32_t last_time = 0;
  uint32_t now = time_us_32();

  if (now - last_time < DEBOUNCE_US)
    return;

  last_time = now;

  // Left encoder rotation
  if (gpio_get(GPIO_LB)) {
    if (left_encoder_count < LEFT_ENC_UPPER)
      left_encoder_count++;
  } else {
    if (left_encoder_count > LEFT_ENC_LOWER)
      left_encoder_count--;
  }
}

static void gpio_ra_isr(void) {
  static uint32_t last_time = 0;
  uint32_t now = time_us_32();

  if (now - last_time < DEBOUNCE_US)
    return;

  last_time = now;

  // Right encoder rotation
  if (gpio_get(GPIO_RB)) {
    if (target_ref) {
      if (right_encoder_count_ref < RIGHT_ENC_UPPER_REF)
        right_encoder_count_ref++;
    } else {
      if (right_encoder_count_spec < RIGHT_ENC_UPPER_SPEC)
        right_encoder_count_spec++;
    }
  } else {
    if (target_ref) {
      if (right_encoder_count_ref > RIGHT_ENC_LOWER_REF)
        right_encoder_count_ref--;
    } else {
      if (right_encoder_count_spec > RIGHT_ENC_LOWER_REF)
        right_encoder_count_spec--;
    }
  }
}

static void gpio_rsw_isr(void) {
  static uint32_t last_time = 0;
  uint32_t now = time_us_32();

  if (now - last_time < DEBOUNCE_SW_US)
    return;

  last_time = now;

  // Toggle rotary target
  target_ref = !target_ref;
}

// Single callback for all our GPIO interrupts (one shared IRQ slot instead of
// four). Called by the SDK with the pin that fired and its events.
static void gpio_callback(uint gpio, uint32_t events) {
  if (!(events & GPIO_IRQ_EDGE_FALL))
    return;

  switch (gpio) {
  case GPIO_LSW:
    gpio_lsw_isr();
    break;
  case GPIO_LA:
    gpio_la_isr();
    break;
  case GPIO_RA:
    gpio_ra_isr();
    break;
  case GPIO_RSW:
    gpio_rsw_isr();
    break;
  default:
    break;
  }
}

// -------------------------------------------------------------
//                          Helper Fcns
// -------------------------------------------------------------

void adc_setup() {
  adc_init();
  adc_gpio_init(ADC_PIN0);
  adc_gpio_init(ADC_PIN1);
  adc_gpio_init(ADC_PIN2);
}

void gpio_setup(void) {

  // Initialize GPIOs
  gpio_init(GPIO_LSW);
  gpio_init(GPIO_LB);
  gpio_init(GPIO_LA);
  gpio_init(GPIO_RB);
  gpio_init(GPIO_RA);
  gpio_init(GPIO_RSW);

  // Configure as inputs
  gpio_set_dir(GPIO_LSW, GPIO_IN);
  gpio_set_dir(GPIO_LB, GPIO_IN);
  gpio_set_dir(GPIO_LA, GPIO_IN);
  gpio_set_dir(GPIO_RB, GPIO_IN);
  gpio_set_dir(GPIO_RA, GPIO_IN);
  gpio_set_dir(GPIO_RSW, GPIO_IN);

  // Enable internal pull-up resistors
  gpio_pull_up(GPIO_LSW);
  gpio_pull_up(GPIO_LB);
  gpio_pull_up(GPIO_LA);
  gpio_pull_up(GPIO_RB);
  gpio_pull_up(GPIO_RA);
  gpio_pull_up(GPIO_RSW);

  // Enable falling-edge interrupts. The first call registers gpio_callback
  // (one callback per core for all pins) and enables IO_IRQ_BANK0.
  gpio_set_irq_enabled_with_callback(GPIO_LSW, GPIO_IRQ_EDGE_FALL, true,
                                     gpio_callback);
  gpio_set_irq_enabled(GPIO_LA, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(GPIO_RA, GPIO_IRQ_EDGE_FALL, true);
  gpio_set_irq_enabled(GPIO_RSW, GPIO_IRQ_EDGE_FALL, true);
}

float read_joystick(uint channel) {
  adc_select_input(channel);

  float val = (adc_read() - 2048.0f) / -2048.0f;
  if (channel == ADC_MUX_RX) {
    val = -val;
  }
  if (fabsf(val) < JOYSTICK_DEADZONE) {
    return 0.0f;
  }

  return val;
}

static void start_new_frame(void) {

  cyw43_arch_lwip_begin();

  // Increment frame ID
  frame_id++;

  // Reset received packet counter
  packets_received = 0;

  // Reset row tracking
  memset(row_received, 0, sizeof(row_received));

  // Start timeout timer
  frame_start_time = time_us_32();

  // Accept incoming computation results
  frame_in_progress = true;

  cyw43_arch_lwip_end();
}

void send_udp_message(const ip_addr_t *ip_addr, u16_t port, const void *data,
                      u16_t len) {
  // ---- lwIP work only between begin/end ----
  err_t er = ERR_MEM;
  cyw43_arch_lwip_begin();

  // Allocate a PBUF
  struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
  if (p != NULL) {
    // Pointer to the payload of the pbuf
    char *req = (char *)p->payload;

    // Fill the pbuf
    memcpy(req, data, len);

    // Send the UDP packet
    er = udp_sendto(udp_rx_pcb, p, ip_addr, port);

    // Free the PBUF
    pbuf_free(p);
  }

  cyw43_arch_lwip_end();
  // ---- lock released ----

  // Report problems after releasing the lock
  if (p == NULL)
    printf("out of lwIP memory, skipping this send\n");
  else if (er != ERR_OK)
    printf("Failed to send UDP packet! error=%d\n", er);
}

bool seen_worker(ip_addr_t ip_addr) {
  // my own broadcast can come back from the access point: treat myself as
  // already seen
  if (ip_addr_eq(&ip_addr, netif_ip_addr4(netif_default)))
    return true;
  for (int i = 0; i < tot_workers; i++) {
    if (ip_addr_eq(&ip_addr, &seen_ip_addrs[i])) {
      return true;
    }
  }
  return false;
}

// broadcast ready signal to all workers and initialize based on responses (for
// 5 seconds only)
void get_workers_automatically() {
  uint32_t start = time_us_32();
  uint32_t last_broadcast = start - TIME_500MS_US;

  while ((time_us_32() - start < TIME_5S_US) && (tot_workers < MAX_WORKERS)) {

    if ((uint32_t)(time_us_32() - last_broadcast) > TIME_500MS_US) {
      send_udp_message(IP_ADDR_BROADCAST, UDP_PORT, "READY", 5);
      last_broadcast = time_us_32();
    }

    udp_msg_t msg;
    if (queue_try_remove(&rx_queue, &msg)) {
      // not seen this IP and received ACK signal
      if (!seen_worker(msg.from) && tot_workers < MAX_WORKERS &&
          strcmp(msg.data, "ACK") == 0) {
        seen_ip_addrs[tot_workers] = msg.from;
        active_workers[tot_workers] = true;
        tot_workers++;
      }
    } else {
      sleep_ms(1); // nothing yet, so don't spin flat out
    }
  }
  cyw43_arch_lwip_begin();
  discovering_workers = false;
  cyw43_arch_lwip_end();
}

// -------------------------------------------------------------
//                          Protothreads
// -------------------------------------------------------------

static PT_THREAD(protothread_state(struct pt *pt)) {
  PT_BEGIN(pt);

  PT_INTERVAL_INIT();

  float x_mov;
  float y_mov;
  float rot_mov;
  // static int count = 0;

  global_state.camera_loc = ((Point3){0.0f, 0.0f, 0.0f});
  global_state.pitch = 0.0f;
  global_state.yaw = 0.0f;

  global_state.ambient_light = DEFAULT_LIGHT;
  global_state.reflect = DEFAULT_REFLECT;
  global_state.specular = DEFAULT_SPECULAR;

  while (1) {

    adc_select_input(ADC_MUX_RX);
    x_mov = read_joystick(ADC_MUX_RX);
    global_state.camera_loc.x += x_mov * MOVEMENT_SPEED * STATE_DT;

    adc_select_input(ADC_MUX_RY);
    y_mov = read_joystick(ADC_MUX_RY);
    global_state.camera_loc.z += y_mov * MOVEMENT_SPEED * STATE_DT;

    adc_select_input(ADC_MUX_LY);
    rot_mov = read_joystick(ADC_MUX_LY);

    if (target_yaw) {
      global_state.yaw += rot_mov * ROTATION_SPEED * STATE_DT;
    } else {
      global_state.pitch += rot_mov * ROTATION_SPEED * STATE_DT;
    }

    global_state.ambient_light = left_encoder_count * LEFT_ENC_INC;

    if (target_ref) {
      global_state.reflect = right_encoder_count_ref * RIGHT_ENC_INC;
    } else {
      global_state.specular = 1 << right_encoder_count_spec;
    }

    // Check for timeout of the frame
    cyw43_arch_lwip_begin();
    if (frame_in_progress &&
        time_us_32() - frame_start_time >= FRAME_TIMEOUT_US) {
      finish_frame_locked();
    }
    cyw43_arch_lwip_end();

    // if (count == 20) {
    //   printf("Camera: (%.2f, %.2f, %.2f), "
    //          "Yaw: %.2f, Pitch: %.2f, "
    //          "Mode: %s, "
    //          "Mode_r: %s, "
    //          "Ambient %f, "
    //          "R Encoder (REF): %f"
    //          " R Encoder (SPEC): %d\n",
    //          global_state.camera_loc.x, global_state.camera_loc.y,
    //          global_state.camera_loc.z, global_state.yaw, global_state.pitch,
    //          target_yaw ? "YAW" : "PITCH", target_ref ? "REF" : "SPEC",
    //          global_state.ambient_light, global_state.reflect,
    //          global_state.specular);
    //   count = 0;
    // } else {
    //   count++;
    // }

    PT_YIELD_INTERVAL(STATE_UPDATE_US);
  }

  PT_END(pt);
}

static PT_THREAD(protothread_frame(struct pt *pt)) {
  // Begin thread
  PT_BEGIN(pt);

  while (1) {
    // wait for start of frame for semaphorer
    PT_SEM_SDK_WAIT(pt, &new_frame);
    start_new_frame();

    for (int i = 0; i < tot_workers; i++) {
      frame_msg_t m = {frame_id,
                       TYPE_JOB,
                       i,
                       tot_workers,
                       global_state.camera_loc.x,
                       global_state.camera_loc.y,
                       global_state.camera_loc.z,
                       global_state.yaw,
                       global_state.pitch,
                       global_state.ambient_light,
                       global_state.reflect,
                       global_state.specular};

      send_udp_message(&seen_ip_addrs[i], UDP_PORT, &m, sizeof(m));
    }
  } // END WHILE(1)

  PT_END(pt);
}

// -------------------------------------------------------------
//                          Core 1
// -------------------------------------------------------------

// Core 1 only runs the display. DVIinit() installs the DMA interrupt on the
// core that calls it, so the time-critical scanline interrupt runs here, away
// from WiFi, lwIP and everything else on core 0.
void core1_main(void) {
  DVIinit();
  while (true)
    __wfi(); // sleep until the next interrupt
}

// -------------------------------------------------------------
//                              main
// -------------------------------------------------------------

int main() {
  // Overclock
  vreg_disable_voltage_limit();
  vreg_set_voltage(VREG_VOLTAGE_1_30);

  // set at 300 MHz
  set_sys_clock_khz(300000, false);

  // stablize clock
  sleep_ms(10);

  // record clock for HSTX setup
  sys_clock_actual = clock_get_hz(clk_sys);

  // Initialize stdio
  stdio_init_all();

  // Connect to WiFi
  if (connectWifi(WIFI_SSID, WIFI_PASSWORD, auth)) {
    printf("Failed connection.\n");
  }

  // Initialize DVI on core 1 (sys_clock_actual is already set above)
  multicore_reset_core1();
  multicore_launch_core1(core1_main);

  // Initialize ADC
  adc_setup();

  // Initialize GPIOs and interrupts
  gpio_setup();

  // Initialize queue and sempahore
  queue_init(&rx_queue, sizeof(udp_msg_t),
             16); // for processing startup messages
  sem_init(&new_frame, 1, 1);

  // UDP receive ISR init (locks lwIP internally)
  udpecho_raw_init();

  // automatically discover workers
  get_workers_automatically();

  // Release any additional queue memory
  queue_free(&rx_queue);

  // Confirm number of workers
  printf("==========HOST=========\n");
  printf("Total Workers: %d\n", tot_workers);
  for (int i = 0; i < tot_workers; i++) {
    printf("Found worker with IP Addr: %s\n", ipaddr_ntoa(&seen_ip_addrs[i]));
  }
  printf("=======================\n");

  // add threads
  pt_add_thread(protothread_state);
  pt_add_thread(protothread_frame);

  // start scheduler
  pt_schedule_start;
}
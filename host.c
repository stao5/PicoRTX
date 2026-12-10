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
// #include "pico/multicore.h"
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
#include <stdint.h>
#include <inttypes.h>
#include <stdlib.h>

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

#define DEFAULT_LIGHT 0.2f

#define LEFT_ENC_UPPER (int32_t)(1.0f / LEFT_ENC_INC)
#define LEFT_ENC_LOWER (int32_t)(0.0f / LEFT_ENC_INC)
#define LEFT_ENC_DEFAULT (DEFAULT_LIGHT / LEFT_ENC_INC)

#define MOVEMENT_SPEED 1.0f
#define ROTATION_SPEED 1.5f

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

// Benchmark control packets (same wire format on host and worker).
#define BENCHMARK_ENABLE 1
#define BENCH_STATS_REQ  0x42535451u
#define BENCH_STATS_RESP 0x42535452u
#define BENCH_PING       0x4250494eu
#define BENCH_PONG       0x42504f4eu
#define BENCH_RESET      0x42525354u

typedef struct {
  uint32_t magic;
  uint32_t token;
} bench_control_t;

typedef struct {
  uint32_t magic;
  uint32_t token;
  uint32_t attempted;
  uint32_t sent;
  uint32_t errors;
} bench_report_t;

_Static_assert(sizeof(bench_control_t) == 8, "control wire size");
_Static_assert(sizeof(bench_report_t) == 20, "report wire size");


#define RENDER_WIDTH 320
#define RENDER_HEIGHT 240

#define PIXEL_BYTES 4
#define ROW_BYTES (RENDER_WIDTH * PIXEL_BYTES)

#define RENDER_HEADER_BYTES 6 // frame ID, row ID, uint32_t sequence
#define RENDER_DATA_BYTES ROW_BYTES
#define RENDER_PACKET_BYTES (RENDER_HEADER_BYTES + RENDER_DATA_BYTES)
#define PACKETS_PER_FRAME RENDER_HEIGHT

// Benchmark uses a fixed scene and a longer deadline to avoid
// truncating slow single-worker frames. Normal mode keeps the old deadline.
#if BENCHMARK_ENABLE
#define FRAME_TIMEOUT_US 5000000u
#define BENCHMARK_FRAMES 100u
#define BENCH_WARMUP_FRAMES 5u
#define BENCH_RTT_SAMPLES 100u
#define BENCH_REPORT_RETRIES 30u

#define BENCH_SAMPLE_STRIDE 128u
#define BENCH_PACKET_SAMPLES 256u
#define BENCH_MAX_SEQUENCE (BENCHMARK_FRAMES * RENDER_HEIGHT)
#else
#define FRAME_TIMEOUT_US 500000u
#endif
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
} frame_msg_t;

// State calculation globals
static volatile int32_t left_encoder_count = LEFT_ENC_DEFAULT;
static volatile int32_t right_encoder_count = 0;
static volatile bool target_yaw = true;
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

#if BENCHMARK_ENABLE
// Exact sequence bitmap for this bounded test, per worker. No heap allocation.
typedef struct {
  uint32_t rx_packets, unique_packets, duplicates, reordered, untracked;
  uint32_t highest_sequence, last_rx_time, last_interval;
  uint64_t jitter_sum;
  uint32_t jitter_count;
  uint8_t seen[(BENCH_MAX_SEQUENCE + 7u) / 8u];
} bench_rx_t;

typedef struct {
  uint32_t latency_us, interval_us;
  uint16_t rows;
} bench_frame_t;

typedef struct {
  uint32_t elapsed_us, interval_us, jitter_us;
} bench_packet_sample_t;

static bench_rx_t bench_rx[MAX_WORKERS];
static bench_frame_t bench_frames[BENCHMARK_FRAMES];
static bench_packet_sample_t bench_samples[MAX_WORKERS][BENCH_PACKET_SAMPLES];
static uint16_t bench_sample_count[MAX_WORKERS];
static bench_report_t bench_reports[MAX_WORKERS];
static bool bench_report_received[MAX_WORKERS];
static uint32_t bench_rtt[MAX_WORKERS][BENCH_RTT_SAMPLES]; // zero = no response
static uint32_t bench_count, bench_complete, bench_useful_rows;
static uint32_t bench_start, bench_render_end, bench_last_rx, bench_prev_complete;
static uint32_t bench_job_errors;
static bool bench_collect;
static uint32_t bench_report_token;
static uint32_t bench_run;
static uint32_t bench_warmup_count;
static bool bench_measuring;
static bool bench_ping_pending;
static uint32_t bench_ping_token, bench_ping_start, bench_ping_sample;
static int bench_ping_worker;
#endif

// -------------------------------------------------------------
//                       ISRs and Callbacks
// -------------------------------------------------------------

#if BENCHMARK_ENABLE
// Called only from the lwIP receive callback, before late rows are discarded.
static void bench_record_rx(int worker, uint32_t sequence) {
  if (!bench_collect) return;
  bench_rx_t *s = &bench_rx[worker];
  uint32_t now = time_us_32();
  bench_last_rx = now;

  if (s->rx_packets) {
    uint32_t interval = now - s->last_rx_time;
    uint32_t jitter = 0;
    if (s->rx_packets > 1) {
      jitter = interval > s->last_interval ? interval - s->last_interval
                                          : s->last_interval - interval;
      s->jitter_sum += jitter;
      s->jitter_count++;
      if (s->rx_packets % BENCH_SAMPLE_STRIDE == 0 &&
          bench_sample_count[worker] < BENCH_PACKET_SAMPLES) {
        bench_packet_sample_t *sample =
            &bench_samples[worker][bench_sample_count[worker]++];
        *sample = (bench_packet_sample_t){now - bench_start, interval, jitter};
      }
    }
    s->last_interval = interval;
  }
  s->last_rx_time = now;
  s->rx_packets++;

  if (sequence >= BENCH_MAX_SEQUENCE) {
    s->untracked++;
    return;
  }
  uint8_t mask = (uint8_t)(1u << (sequence & 7u));
  uint8_t *entry = &s->seen[sequence >> 3];
  if (*entry & mask) {
    s->duplicates++;
    return;
  }
  *entry |= mask;
  if (s->unique_packets && sequence < s->highest_sequence)
    s->reordered++;
  if (!s->unique_packets || sequence > s->highest_sequence)
    s->highest_sequence = sequence;
  s->unique_packets++;
}

static void bench_control_rx(struct pbuf *p, int worker) {
  if (bench_collect && p->tot_len == sizeof(bench_report_t)) {
    bench_report_t report;
    if (pbuf_copy_partial(p, &report, sizeof(report), 0) == sizeof(report) &&
        report.magic == BENCH_STATS_RESP && report.token == bench_report_token) {
      bench_reports[worker] = report;
      bench_report_received[worker] = true;
    }
  } else if (p->tot_len == sizeof(bench_control_t)) {
    bench_control_t pong;
    if (pbuf_copy_partial(p, &pong, sizeof(pong), 0) == sizeof(pong) &&
        pong.magic == BENCH_PONG && bench_ping_pending &&
        worker == bench_ping_worker && pong.token == bench_ping_token) {
      bench_rtt[worker][bench_ping_sample] = time_us_32() - bench_ping_start;
      bench_ping_pending = false;
    }
  }
}
#endif

static void finish_frame_locked(void) {

  // Prevent finishing the same frame twice
  if (!frame_in_progress)
    return;

  frame_in_progress = false;

  frame_end_time = time_us_32();

#if BENCHMARK_ENABLE
  if (!bench_measuring) {
    bench_warmup_count++;
  } else if (bench_collect && bench_count < BENCHMARK_FRAMES) {
    bench_frame_t *sample = &bench_frames[bench_count++];
    sample->latency_us = frame_end_time - frame_start_time;
    sample->rows = packets_received;
    bench_useful_rows += packets_received;
    if (packets_received == PACKETS_PER_FRAME) {
      if (bench_complete)
        sample->interval_us = frame_end_time - bench_prev_complete;
      bench_prev_complete = frame_end_time;
      bench_complete++;
    }
    bench_render_end = frame_end_time;
  }
#endif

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

#if BENCHMARK_ENABLE
        if (p->tot_len == RENDER_PACKET_BYTES) {
          uint32_t sequence;
          if (pbuf_copy_partial(p, &sequence, sizeof(sequence), 2) == sizeof(sequence))
            bench_record_rx(i, sequence);
        } else {
          bench_control_rx(p, i);
          break;
        }
#endif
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
    right_encoder_count++;
  } else {
    right_encoder_count--;
  }
}

static void gpio_rsw_isr(void) {
  static uint32_t last_time = 0;
  uint32_t now = time_us_32();

  if (now - last_time < DEBOUNCE_SW_US)
    return;

  last_time = now;

  // Right switch pressed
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
#if BENCHMARK_ENABLE
  if (bench_measuring && !bench_count) {
    bench_start = frame_start_time;
    bench_last_rx = frame_start_time;
    bench_collect = true;
  }
#endif

  // Accept incoming computation results
  frame_in_progress = true;

  cyw43_arch_lwip_end();
}

err_t send_udp_message(const ip_addr_t *ip_addr, u16_t port, const void *data,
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

  // Avoid serial output during measurements.
  return er;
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

#if !BENCHMARK_ENABLE
  float x_mov;
  float y_mov;
  float rot_mov;
#endif

  global_state.camera_loc = ((Point3){0.0f, 0.0f, 0.0f});
  global_state.pitch = 0.0f;
  global_state.yaw = 0.0f;
  global_state.ambient_light = 0.2f;

  while (1) {

#if !BENCHMARK_ENABLE
    adc_select_input(ADC_MUX_RX);
    x_mov = read_joystick(ADC_MUX_RX);
    global_state.camera_loc.x += x_mov * MOVEMENT_SPEED * STATE_DT;

    adc_select_input(ADC_MUX_RY);
    y_mov = read_joystick(ADC_MUX_RY);
    global_state.camera_loc.y += y_mov * MOVEMENT_SPEED * STATE_DT;

    adc_select_input(ADC_MUX_LY);
    rot_mov = read_joystick(ADC_MUX_LY);
    if (target_yaw) {
      global_state.yaw += rot_mov * ROTATION_SPEED * STATE_DT;
    } else {
      global_state.pitch += rot_mov * ROTATION_SPEED * STATE_DT;
    }

    global_state.ambient_light = left_encoder_count * LEFT_ENC_INC;
#endif

    // if (count == 20) {
    //   printf("Camera: (%.2f, %.2f, %.2f), "
    //          "Yaw: %.2f, Pitch: %.2f, "
    //          "Mode: %s, "
    //          "L Encoder: %ld, R Encoder: %ld\n",
    //          global_state.camera_loc.x, global_state.camera_loc.y,
    //          global_state.camera_loc.z, global_state.yaw, global_state.pitch,
    //          target_yaw ? "YAW" : "PITCH", (long)left_encoder_count,
    //          (long)right_encoder_count);
    //   count = 0;
    // } else {
    //   count++;
    // }

    // Check for timeout of the frame
    cyw43_arch_lwip_begin();
    if (frame_in_progress &&
        time_us_32() - frame_start_time >= FRAME_TIMEOUT_US) {
      finish_frame_locked();
    }
    cyw43_arch_lwip_end();

    PT_YIELD_INTERVAL(STATE_UPDATE_US);
  }

  PT_END(pt);
}

#if BENCHMARK_ENABLE
// These helpers synchronize with the lwIP callback using the same lock
// as the existing frame management code.
static bool bench_all_reports(void) {
  bool ready = true;
  cyw43_arch_lwip_begin();
  for (int i = 0; i < tot_workers; i++)
    if (!bench_report_received[i]) ready = false;
  cyw43_arch_lwip_end();
  return ready;
}

static void bench_request_reports(void) {
  bench_control_t request = {BENCH_STATS_REQ, bench_report_token};
  for (int i = 0; i < tot_workers; i++) {
    cyw43_arch_lwip_begin();
    bool received = bench_report_received[i];
    cyw43_arch_lwip_end();
    if (!received)
      send_udp_message(&seen_ip_addrs[i], UDP_PORT, &request, sizeof(request));
  }
}

static void bench_start_ping(int worker, uint32_t sample) {
  bench_control_t ping = {BENCH_PING, bench_run * 100000u + (uint32_t)worker * BENCH_RTT_SAMPLES + sample + 1u};
  cyw43_arch_lwip_begin();
  bench_ping_worker = worker;
  bench_ping_sample = sample;
  bench_ping_token = ping.token;
  bench_ping_start = time_us_32();
  bench_ping_pending = true;
  cyw43_arch_lwip_end();
  if (send_udp_message(&seen_ip_addrs[worker], UDP_PORT, &ping, sizeof(ping)) != ERR_OK) {
    cyw43_arch_lwip_begin();
    bench_ping_pending = false;
    cyw43_arch_lwip_end();
  }
}

static bool bench_ping_finished(void) {
  cyw43_arch_lwip_begin();
  bool finished = !bench_ping_pending;
  if (!finished && time_us_32() - bench_ping_start >= 500000u) {
    bench_ping_pending = false;
    finished = true;
  }
  cyw43_arch_lwip_end();
  return finished;
}

// Runs only between measurements; Wi-Fi background callback stays active.
// Reset counters after warm-up, once every worker is idle.
static bool bench_begin_measurement(void) {
  cyw43_arch_lwip_begin();
  bench_report_token = 2u;
  memset(bench_report_received, 0, sizeof(bench_report_received));
  bench_collect = true;
  cyw43_arch_lwip_end();
  bench_control_t reset = {BENCH_RESET, bench_report_token};
  for (uint32_t retry = 0; retry < BENCH_REPORT_RETRIES; retry++) {
    if (bench_all_reports()) break;
    for (int i = 0; i < tot_workers; i++)
      send_udp_message(&seen_ip_addrs[i], UDP_PORT, &reset, sizeof(reset));
    sleep_ms(500);
  }
  bool ready = bench_all_reports();
  sleep_ms(1000); // Drain warm-up traffic before the measurement epoch.
  cyw43_arch_lwip_begin();
  bench_collect = false;
  memset(bench_rx, 0, sizeof(bench_rx));
  memset(bench_frames, 0, sizeof(bench_frames));
  memset(bench_sample_count, 0, sizeof(bench_sample_count));
  memset(bench_reports, 0, sizeof(bench_reports));
  memset(bench_report_received, 0, sizeof(bench_report_received));
  memset(bench_rtt, 0, sizeof(bench_rtt));
  bench_count = bench_complete = bench_useful_rows = 0;
  bench_start = bench_render_end = bench_last_rx = bench_prev_complete = 0;
  bench_job_errors = 0;
  bench_ping_pending = false;
  bench_report_token = 3u;
  bench_measuring = ready;
  cyw43_arch_lwip_end();
  return ready;
}

// All calculations and printing occur after the measurement window.
static int bench_compare_u32(const void *a, const void *b) {
  uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
  return (x > y) - (x < y);
}

static void bench_print_timing(const char *label, uint32_t *values, size_t n) {
  if (!n) { printf("%s: unavailable\n", label); return; }
  uint64_t sum = 0;
  for (size_t i = 0; i < n; i++) sum += values[i];
  qsort(values, n, sizeof(*values), bench_compare_u32);
  double median = ((double)values[(n - 1) / 2] + values[n / 2]) / 2.0;
  size_t p99 = (99u * n + 99u) / 100u - 1u;
  printf("%s (ms): mean=%.3f, median=%.3f, P99=%.3f, min=%.3f, max=%.3f\n",
         label, (double)sum / n / 1000.0, median / 1000.0,
         values[p99] / 1000.0, values[0] / 1000.0, values[n-1] / 1000.0);
}

static void bench_print_results(void) {
  static uint32_t timings[BENCHMARK_FRAMES + MAX_WORKERS * BENCH_RTT_SAMPLES];
  uint32_t render_us = bench_render_end - bench_start;
  uint32_t rx_us = 0;
  uint64_t sent = 0, received = 0, unique = 0, duplicates = 0, reordered = 0;
  uint64_t errors = 0, jitter_sum = 0, jitter_count = 0;
  bool reports_ok = true;
  for (int i = 0; i < tot_workers; i++) {
    bench_rx_t *s = &bench_rx[i];
    bench_report_t *r = &bench_reports[i];
    if (s->rx_packets) rx_us = bench_last_rx - bench_start;
    sent += r->sent; errors += r->errors;
    received += s->rx_packets; unique += s->unique_packets;
    duplicates += s->duplicates; reordered += s->reordered;
    jitter_sum += s->jitter_sum; jitter_count += s->jitter_count;
    if (!bench_report_received[i] || s->untracked || r->sent < s->unique_packets ||
        (uint64_t)r->sent + r->errors != r->attempted) reports_ok = false;
  }
  uint32_t network_us = rx_us > render_us ? rx_us : render_us;
  double fps = render_us ? (double)bench_complete * 1000000.0 / render_us : 0.0;
  printf("\n========== TEST %lu: %u WORKERS / %u CORES ==========\n",
         (unsigned long)bench_run, (unsigned)tot_workers, (unsigned)tot_workers * 2u);
  printf("\nNETWORK PERFORMANCE (worker-to-host row traffic)\n");
  if (reports_ok && network_us)
    printf("Transmit throughput: %.3f Mbps\n", (double)sent * RENDER_PACKET_BYTES * 8.0 / network_us);
  else printf("Transmit throughput: unavailable\n");
  if (network_us)
    printf("Receive throughput: %.3f Mbps\n", (double)received * RENDER_PACKET_BYTES * 8.0 / network_us);
  if (render_us)
    printf("Goodput (accepted pixel data): %.3f Mbps\n", (double)bench_useful_rows * ROW_BYTES * 8.0 / render_us);
  printf("Rendering window: %.3f s; observed row-traffic window: %.3f s\n", render_us / 1000000.0, network_us / 1000000.0);
  if (reports_ok && sent) {
    printf("Packet loss: %" PRIu64 " / %" PRIu64 " (%.3f%%)\n", sent-unique, sent, 100.0 * (sent-unique)/sent);
    printf("Local transmission errors: %" PRIu64 "\n", errors);
  } else printf("Packet loss: unavailable (missing/inconsistent worker report or no sends)\n");
  printf("Packets received: %" PRIu64 "\n", received);
  if (!reports_ok) printf("WARNING: incomplete or inconsistent packet accounting; loss/TX unavailable.\n");
  printf("Duplicate packets: %" PRIu64, duplicates);
  if (received) printf(" (%.3f%%)", 100.0 * duplicates / received);
  printf("\nReordered packets: %" PRIu64, reordered);
  if (unique) printf(" (%.3f%%)", 100.0 * reordered / unique);
  printf("\n");
  if (jitter_count) printf("Mean packet interarrival jitter: %.3f us\n", (double)jitter_sum / jitter_count);
  else printf("Mean packet interarrival jitter: unavailable\n");
  printf("Host job send errors: %lu\n", (unsigned long)bench_job_errors);
  size_t n = 0;
  for (int i = 0; i < tot_workers; i++) {
    for (size_t j = 0; j < BENCH_RTT_SAMPLES; j++)
      if (bench_rtt[i][j]) timings[n++] = bench_rtt[i][j];
  }
  bench_print_timing("Idle round-trip latency", timings, n);
  printf("RTT responses: %u / %u\n", (unsigned)n, (unsigned)tot_workers * BENCH_RTT_SAMPLES);
  printf("\nRENDERING PERFORMANCE\n");
  printf("Completed frames: %lu / %lu\n", (unsigned long)bench_complete, (unsigned long)bench_count);
  printf("Frame rate: %.3f FPS\n", fps);
  if (bench_count) printf("Frame drop rate: %.3f%%\n", 100.0 * (bench_count-bench_complete)/bench_count);
  n = 0;
  for (size_t i = 0; i < bench_count; i++)
    if (bench_frames[i].rows == PACKETS_PER_FRAME) timings[n++] = bench_frames[i].latency_us;
  bench_print_timing("Complete-frame latency", timings, n);
  n = 0;
  uint32_t previous = 0;
  uint64_t frame_jitter_sum = 0;
  size_t frame_jitter_count = 0;
  for (size_t i = 0; i < bench_count; i++) {
    uint32_t interval = bench_frames[i].interval_us;
    if (!interval) continue;
    timings[n++] = interval;
    if (previous) {
      frame_jitter_sum += interval > previous ? interval-previous : previous-interval;
      frame_jitter_count++;
    }
    previous = interval;
  }
  bench_print_timing("Inter-frame interval", timings, n);
  if (frame_jitter_count) printf("Mean inter-frame jitter: %.3f ms\n", (double)frame_jitter_sum / frame_jitter_count / 1000.0);
  else printf("Mean inter-frame jitter: unavailable\n");
  printf("\nSCALABILITY: compare FPS with the independent one-worker run.\n");
  printf("Speedup = FPS / baseline FPS; efficiency = speedup / workers * 100.\n");
  printf("================================================\n");
}
#endif

static PT_THREAD(protothread_frame(struct pt *pt)) {
  // Begin thread
  PT_BEGIN(pt);

  while (1) {
    // wait for start of frame for semaphorer
    PT_SEM_SDK_WAIT(pt, &new_frame);
#if BENCHMARK_ENABLE
    if (!bench_measuring && bench_warmup_count >= BENCH_WARMUP_FRAMES) {
      printf("Warm-up finished. Resetting measurement counters...\n");
      if (!bench_begin_measurement()) {
        printf("Worker reset failed. Reset host and all workers and retry.\n");
        while (1) { PT_YIELD(pt); }
      }
      printf("Measuring %u frame attempts...\n", (unsigned)BENCHMARK_FRAMES);
    }
    // Final frame has finished. Do not dispatch another job.
    if (bench_count >= BENCHMARK_FRAMES) {
      static uint32_t retry, sample, wait_start;
      static int worker;
      // Workers reply only after both cores and their TX queue are idle.
      for (retry = 0; retry < BENCH_REPORT_RETRIES; retry++) {
        if (bench_all_reports()) break;
        bench_request_reports();
        wait_start = time_us_32();
        PT_YIELD_UNTIL(pt, time_us_32() - wait_start >= 500000u);
      }
      // Give in-flight UDP rows a bounded grace period to arrive.
      wait_start = time_us_32();
      PT_YIELD_UNTIL(pt, time_us_32() - wait_start >= 1000000u);
      cyw43_arch_lwip_begin();
      bench_collect = false;
      cyw43_arch_lwip_end();

      printf("Measuring idle round-trip latency...\n");
      // Separate idle-network RTT experiment: one outstanding ping at a time.
      for (worker = 0; worker < tot_workers; worker++) {
        for (sample = 0; sample < BENCH_RTT_SAMPLES; sample++) {
          bench_start_ping(worker, sample);
          PT_YIELD_UNTIL(pt, bench_ping_finished());
          wait_start = time_us_32();
          PT_YIELD_UNTIL(pt, time_us_32() - wait_start >= 20000u);
        }
      }
      bench_print_results();
      printf("BENCHMARK COMPLETE. Save this output.\n");
      printf("Reset host and all participating workers for another test.\n");
      while (1) { PT_YIELD(pt); }
    }
#endif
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
                       global_state.ambient_light};

      err_t status = send_udp_message(&seen_ip_addrs[i], UDP_PORT, &m, sizeof(m));
#if BENCHMARK_ENABLE
      if (bench_measuring && status != ERR_OK) bench_job_errors++;
#else
      (void)status;
#endif
    }
  } // END WHILE(1)

  PT_END(pt);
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

  // Initialize DVI
  DVIinit();

  // Initialize ADC
  adc_setup();

  // Initialize GPIOs and interrupts
  gpio_setup();

  //   // Initialize second core
  //   multicore_reset_core1();
  //   multicore_launch_core1(&core1_main);

  // Initialize queue and sempahore
  queue_init(&rx_queue, sizeof(udp_msg_t),
             16); // for processing startup messages
  sem_init(&new_frame, 1, 1);

  // UDP receive ISR init (locks lwIP internally)
  udpecho_raw_init();

#if BENCHMARK_ENABLE
  printf("\n=== SINGLE-RUN RAY TRACING BENCHMARK ===\n");
  printf("Power on/reset participating workers, then press ENTER.\n");
  int ch;
  do { ch = getchar_timeout_us(100000); } while (ch != '\r' && ch != '\n');
  get_workers_automatically();
  if (!tot_workers) {
    printf("No workers discovered. Reset host and workers and retry.\n");
    return 1;
  }
  bench_run = tot_workers;
  printf("Discovered %u worker(s). Warming up for %u frame attempts...\n",
         (unsigned)tot_workers, (unsigned)BENCH_WARMUP_FRAMES);
#else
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

  if (tot_workers == 0) {
    printf("No workers discovered; reset and retry.\n");
    return 1;
  }

#endif

  // add threads
  pt_add_thread(protothread_state);
  pt_add_thread(protothread_frame);

  // start scheduler
  pt_schedule_start;
}
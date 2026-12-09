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
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "hardware/vreg.h"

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

// Include protothreads
#include "pt_cornell_rp2040_v1_4.h"

// -------------------------------------------------------------
//                    Macros and Custom Types
// -------------------------------------------------------------

#define TIME_5S_US 5000000
#define MAX_WORKERS 4

// =============
// WIFI Macros
// =============

// Destination port and IP address
#define UDP_PORT 1234
#define BROADCAST_TARGET "255.255.255.255"
#define BEACON_TARGET "172.20.10.1"

// Maximum length of our message
#define BEACON_MSG_LEN_MAX 127

// -------------------------------------------------------------
//                           Globals
// -------------------------------------------------------------

// ===================
// WiFi GLOBALS
// ===================

// Protocol control block for UDP receive connection
static struct udp_pcb *udp_rx_pcb;

// Buffer in which to copy received messages
char received_data[BEACON_MSG_LEN_MAX];

// Semaphore for signaling a new received message
semaphore_t new_message;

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
char tot_workers = 0;

// -------------------------------------------------------------
//                       ISRs and Callbacks
// -------------------------------------------------------------

// WiFi Callback if we receive a message
// eventually need to modify between startup packets and general packets

static void udpecho_raw_recv(void *arg, struct udp_pcb *upcb, struct pbuf *p,
                             const ip_addr_t *addr, u16_t port) {
  LWIP_UNUSED_ARG(arg);

  // Check that there's something in the pbuf
  if (p != NULL) {
    // Copy the contents of the payload
    uint16_t len = p->tot_len;

    // truncate to max copy length
    if (len > BEACON_MSG_LEN_MAX - 1)
      len = BEACON_MSG_LEN_MAX - 1;

    // copy only our accepted max length

    udp_msg_t msg;

    msg.len = len;

    pbuf_copy_partial(p, msg.data, len, 0);
    msg.data[len] = '\0'; // so printf("%s") stops here

    msg.from = *addr;
    msg.port = port;

    // enqueue received message
    queue_try_add(&rx_queue, &msg);

    pbuf_free(p); // drop the memset of the payload entirely
  } else
    printf("NULL pt in callback");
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

// -------------------------------------------------------------
//                          Helper Fcns
// -------------------------------------------------------------

bool seen_worker(ip_addr_t ip_addr) {
  // my own broadcast can come back from the access point: treat myself as
  // already seen
  if (ip_addr_eq(&ip_addr, netif_ip_addr4(netif_default)))
    return true;
  for (int i = 0; i < MAX_WORKERS; i++) {
    if (ip_addr_eq(&ip_addr, &seen_ip_addrs[i])) {
      return true;
    }
  }
  return false;
}

void broadcast_ready() {
  // create message
  char buf[10];
  snprintf(buf, 10, "READY");

  // ---- lwIP work only between begin/end ----
  err_t er = ERR_MEM;
  cyw43_arch_lwip_begin();

  // Allocate a PBUF
  struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, 10, PBUF_RAM);
  if (p != NULL) {
    // Pointer to the payload of the pbuf
    char *req = (char *)p->payload;

    // Fill the pbuf
    memcpy(req, buf, 10);

    // Send the UDP packet
    er = udp_sendto(udp_rx_pcb, p, IP_ADDR_BROADCAST, UDP_PORT);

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

void ack_worker(ip_addr_t ip_addr) {

  // create message
  char buf[10];
  snprintf(buf, 10, "ACK");

  // ---- lwIP work only between begin/end ----
  err_t er = ERR_MEM;
  cyw43_arch_lwip_begin();

  // Allocate a PBUF
  struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, 10, PBUF_RAM);
  if (p != NULL) {
    // Pointer to the payload of the pbuf
    char *req = (char *)p->payload;

    // Fill the pbuf
    memcpy(req, buf, 10);

    // Send the UDP packet
    er = udp_sendto(udp_rx_pcb, p, &ip_addr, UDP_PORT);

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

// broadcast ready signal to all workers and initialize based on responses (for
// 5 seconds only)
// TODO: WRITE ONE SEND HELPER, CODE REUSE
void get_workers_automatically() {
  int32_t start = time_us_32();

  while ((uint32_t)(time_us_32() - start) < TIME_5S_US) {
    broadcast_ready();
    udp_msg_t msg;
    if (queue_try_remove(&rx_queue, &msg)) {
      if (!seen_worker(msg.from) && tot_workers < MAX_WORKERS) {
        seen_ip_addrs[tot_workers] = msg.from;
        active_workers[tot_workers] = true;
        ack_worker(msg.from);
        tot_workers++;
      }
    } else {
      sleep_ms(1); // nothing yet, so don't spin flat out
    }
  }
}

// -------------------------------------------------------------
//                          Protothreads
// -------------------------------------------------------------

static PT_THREAD(protothread_receive(struct pt *pt)) {
  // Begin thread
  PT_BEGIN(pt);

  while (1) {
    // Wait on a semaphore
    udp_msg_t msg;
    PT_YIELD_UNTIL(pt, queue_try_remove(&rx_queue, &msg));

    // Print received message
    printf("%s\n", received_data);
  }

  // End thread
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

  //   // Initialize second core
  //   multicore_reset_core1();
  //   multicore_launch_core1(&core1_main);

  // Initialize semaphore
  sem_init(&new_message, 0, 1);
  queue_init(&rx_queue, sizeof(udp_msg_t),
             8); // for processing startup messages

  // UDP receive ISR init (locks lwIP internally)
  udpecho_raw_init();

  // add threads
  pt_add_thread(protothread_receive);

  // start scheduler
  pt_schedule_start;
}
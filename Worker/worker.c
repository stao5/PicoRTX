/**
 * Sean Tao (sjt222@cornell.edu), Michael Grillo (mjg397@cornell.edu), Sam
 * Hunter (sah392@cornell.edu)
 *
 * This demonstrates ray tracing, by demonstrating rendering of 3 spheres
 * with camera centered at origin
 *
 *
 * HARDWARE CONNECTIONS
 *
 *
 * RESOURCES USED
 *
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
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/util/queue.h"

// LWIP libraries
#include "lwip/pbuf.h"
#include "lwip/udp.h"

// Include standard libraries
#include <math.h>
#include <stdio.h>
#include <string.h>

// Include protothreads
#include "pt_cornell_rp2040_v1_4.h"

#include "pico/sem.h"

// -------------------------------------------------------------
//                    Macros and Custom Types
// -------------------------------------------------------------

// Point type
typedef struct Point3_t {
  float x;
  float y;
  float z;
} Point3;

// Color type

typedef struct RGB_t {
  float color[3];
} RGB;

// Sphere

typedef struct Sphere_t {
  Point3 center;
  float radius;
  char color[3];
  int specular;
  float reflectivity;
} Sphere;

// Solution to intersection

typedef struct Soln_t {
  float t1;
  float t2;
} Soln;

typedef struct SphereTimePair_t {
  int8_t idx;
  float t;
} SphereTimePair;

// Light type
typedef enum { LIGHT_AMBIENT, LIGHT_POINT, LIGHT_DIRECTIONAL } lightType;

typedef struct Light_t {
  lightType type;
  float intensity;
  Point3 vect;
} Light;

#define DEBUG_GPIO 11

// ===========
// RTX MACROS
// ===========

#define PI 3.1415926535f
#define ORIGIN ((Point3){0.0f, 0.0f, 0.0f})
#define CAMERA_LOC ORIGIN

#define FRAME_W 320
#define FRAME_H 240

#define CENTER_X (FRAME_W / 2)
#define CENTER_Y (FRAME_H / 2)

#define VPORT_W 1.0f
#define VPORT_H 0.75f
#define CAMERA_TO_VIEWPORT 1.0f // yields a FOV of approximately 53 deg

#define NUM_SPHERES 4
#define NUM_LIGHTS 3

#define RED_POS 0
#define GREEN_POS 1
#define BLUE_POS 2

#define WHITE to_RGB(255, 255, 255)
#define DARK to_RGB(110, 110, 171)

#define REFLECTION_RECURSION 2 // 3 levels of mirroring

#define SURFACE_BIAS 0.01f // offset for shadow/reflection ray origins

// =============
// WIFI Macros
// =============

// Startup ack macros
#define TIME_5S_US 5000000
#define TIME_500MS_US 500000
#define MAX_WORKERS 4
#define BURST_SIZE 3

// Destination port and IP address
#define UDP_PORT 1234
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

// for automatic startup discovery (have we found the host pico?)
bool found_host;
ip_addr_t host_ip_addr;
u16_t host_ip_port;

// received udp message type
typedef struct {
  ip_addr_t from; // sender's IP address
  u16_t port;     // sender's port
  uint16_t len;
  char data[BEACON_MSG_LEN_MAX];
  // later: packet type (startup vs. general), ...
} udp_msg_t;

// System state struct
typedef struct {
  Point3 camera_loc;
  float yaw;
  float pitch;
} syst_state_t;

// Packet format
typedef struct __attribute__((packed)) {
  uint8_t frame_id;
  uint8_t type;
  uint8_t start;
  uint8_t stride;
  float x, y, z;
  float yaw, pitch;
  float ambient_light;
  float reflect;
  int specular;
} frame_msg_t;

typedef struct __attribute__((packed)) {
  uint8_t frame_id;
  uint8_t row;
  uint32_t pixels[FRAME_W];
} row_packet_t;

row_packet_t row_packet[2];

queue_t rx_queue; // in main: queue_init(&rx_queue, sizeof(udp_msg_t), 4);
queue_t tx_queue; // in main: queue_init(&tx_queue, sizeof(row_packet_t), 4);

ip_addr_t seen_ip_addrs[MAX_WORKERS];
bool active_workers[MAX_WORKERS];
char tot_workers = 0;

// ===================
// RAY TRACING GLOBALS
// ===================

// NOTE, we're using 888 RGB, colors are 0-255 per channel

Point3 camera = CAMERA_LOC;
Sphere spheres[NUM_SPHERES] = {
    // FORMAT
    // Center{x, y, z}, radius, rgb{r, g, b}, specular factor (how shiny),
    // reflectivity (how mirror like)
    // RED
    {{0.0f, -1.0f, 3.0f}, 1.0f, {255, 74, 84}, 1, 0.2},
    // GREEN
    {{2.0f, 0.0f, 4.0f}, 1.0f, {36, 255, 171}, -1, 0.3},
    // PURPLE
    {{-2.0f, 0.0f, 4.0f}, 1.0f, {181, 74, 255}, 500, 0.4},
    // YELLOW (BELOW ALL THE OTHERS)
    {{0.0f, -5001.0f, 0.0f}, 5000.0f, {255, 255, 0}, 1000, 0.5}};

// Intensities should not add up to more than 1, so that spots are not
// overexposed
Light lights[3] = {{LIGHT_AMBIENT, 0.2f, {0.0f, 0.0f, 0.0f}},
                   {LIGHT_POINT, 0.6f, {2.0f, 1.0f, 0.0f}},
                   {LIGHT_DIRECTIONAL, 0.2f, {1.0f, 4.0f, 4.0f}}};

// Rotation Matrix
float rot_matrix[3][3]; // recompute once per frame, not per pixel

// Rendering job assignment
bool new_packet = false;

uint8_t render_frame_id = 0;
int render_start = 0;
int render_stride = 1;

// Multicore synchronization
semaphore_t core1_start;
semaphore_t core1_done;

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

// ===================
// WiFi Helpers
// ===================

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

void acknowledge_host() {
  udp_msg_t msg;
  while (!found_host) {
    if (queue_try_remove(&rx_queue, &msg)) {

      // Received READY broadcast from host
      if (!found_host && strcmp(msg.data, "READY") == 0) {
        found_host = true;
        host_ip_addr = msg.from;
        host_ip_port = msg.port;
        send_udp_message(&host_ip_addr, host_ip_port, "ACK", 3);
      }
    } else {
      sleep_ms(1); // nothing yet, so don't spin flat out
    }
  }

  // Broadcast ACK burst once we've found host
  for (int i = 0; i < BURST_SIZE; i++) {
    send_udp_message(&host_ip_addr, host_ip_port, "ACK", 3);
    sleep_ms(200); // send out burst with 200 ms in between
  }
}

// ===================
// RTX Helpers
// ===================

// v1 . v2
float dot(Point3 *x1, Point3 *x2) {
  return x1->x * x2->x + x1->y * x2->y + x1->z * x2->z;
}

// v1 + v2
Point3 add_vec(Point3 *x1, Point3 *x2) {
  return (Point3){x1->x + x2->x, x1->y + x2->y, x1->z + x2->z};
}

// v1 - v2
Point3 sub_vec(Point3 *x1, Point3 *x2) {
  return (Point3){x1->x - x2->x, x1->y - x2->y, x1->z - x2->z};
}

Point3 scalar_mul(Point3 *x1, float scalar) {
  return (Point3){x1->x * scalar, x1->y * scalar, x1->z * scalar};
}

// clamp a 0.0-1.0 color channel and scale it to 0-255
uint8_t to_byte(float v) {
  if (v <= 0.0f)
    return 0;
  if (v >= 1.0f)
    return 255;
  return (uint8_t)(v * 255.0f + 0.5f); // round to the nearest integer
}

RGB to_RGB(char red, char green, char blue) {
  return ((RGB){red / 255.0f, green / 255.0f, blue / 255.0f});
}

// yaw is x-z plane, pitch is x-y plane (IN RADIANS)
void set_camera_rotation(float yaw, float pitch) {
  // cosines
  float cy = cosf(yaw);
  float cp = cosf(pitch);
  // sines
  float sy = sinf(yaw);
  float sp = sinf(pitch);

  // Ry(yaw) * Rx(pitch), multiplied out
  // clang-format off
  rot_matrix[0][0] = cy;  rot_matrix[0][1] = -sy * sp; rot_matrix[0][2] = sy * cp;
  rot_matrix[1][0] = 0;   rot_matrix[1][1] = cp;       rot_matrix[1][2] = sp;
  rot_matrix[2][0] = -sy; rot_matrix[2][1] = -cy * sp; rot_matrix[2][2] = cy * cp;
  // clang-format on
}

// Turn screen coordinates into viewport point vector relative to origin
// note, we asssume the viewport is centered in front of the camera, at the
// prescribed offset distance

// we eventually will want to add rotation support to the viewport,
// note camera is centered in viewport
Point3 canvas_to_viewport(int x, int y) {

  float dx = (float)(x - CENTER_X) * VPORT_W / FRAME_W;
  float dy = (float)(CENTER_Y - y) * VPORT_H / FRAME_H;
  float dz = CAMERA_TO_VIEWPORT;
  // D' = R * D, then offset by the camera position
  return (Point3){camera.x + rot_matrix[0][0] * dx + rot_matrix[0][1] * dy +
                      rot_matrix[0][2] * dz,
                  camera.y + rot_matrix[1][0] * dx + rot_matrix[1][1] * dy +
                      rot_matrix[1][2] * dz,
                  camera.z + rot_matrix[2][0] * dx + rot_matrix[2][1] * dy +
                      rot_matrix[2][2] * dz};
}

// reflect an incoming ray helper about the normal
Point3 reflect_ray(Point3 *ray, Point3 *norm) {
  Point3 rescaled_light_vec = scalar_mul(norm, 2 * dot(norm, ray));
  Point3 reflect_vec = sub_vec(&rescaled_light_vec, ray);

  return reflect_vec;
}

// a sphere is relative easy, can be reduced to quadratic equation
// eventually we may have more shapes
Soln intersect_ray_sphere(Point3 *ov_ptr, Point3 *cam_ptr, Sphere *sphere_ptr) {

  float r = sphere_ptr->radius;
  Point3 co = sub_vec(cam_ptr, &sphere_ptr->center);

  float a = dot(ov_ptr, ov_ptr);
  float b = 2 * dot(&co, ov_ptr);
  float c = dot(&co, &co) - r * r;

  float discrim = b * b - 4 * a * c;

  if (discrim < 0) {
    return (Soln){INFINITY, INFINITY};
  }

  float s1 = (-b - sqrtf(discrim)) / (2 * a);
  float s2 = (-b + sqrtf(discrim)) / (2 * a);

  return (Soln){s1, s2};
}

// caclulates specular scaling effect with Schlick's Approximation (to avoid
// costly pow invocation)

float spec_approx(float x, int n) {
  float denom = (float)n - n * x + x;
  return x / denom;
}

SphereTimePair closest_intersection(Point3 *cam_to_scrn_ptr, Point3 *cam_ptr,
                                    float t_min, float t_max) {

  float closest_t = INFINITY;
  int8_t closest_sphere = -1;

  for (int i = 0; i < NUM_SPHERES; i++) {

    // calculate solutions to ray, sphere intersection
    Soln sols = intersect_ray_sphere(cam_to_scrn_ptr, cam_ptr, &spheres[i]);
    //  only pick closest intersection to draw, think objects stacked in front
    //  of each other
    if (sols.t1 >= t_min && sols.t1 <= t_max && sols.t1 < closest_t) {
      closest_t = sols.t1;
      closest_sphere = i;
    }
    if (sols.t2 >= t_min && sols.t2 <= t_max && sols.t2 < closest_t) {
      closest_t = sols.t2;
      closest_sphere = i;
    }
  }

  SphereTimePair ret = {closest_sphere, closest_t};

  return ret;
}

// return true if there is any intersection with a sphere
bool any_intersection_shadow(Point3 *dir, Point3 *start, float t_min,
                             float t_max, int8_t shapes_idx) {

  for (int i = 0; i < NUM_SPHERES; i++) {

    // skip if shadowing itself
    if (i == shapes_idx)
      continue;

    // calculate solutions to ray, sphere intersection
    Soln sols = intersect_ray_sphere(dir, start, &spheres[i]);
    //  only pick closest intersection to draw, think objects stacked in front
    //  of each other
    if (sols.t1 >= t_min && sols.t1 <= t_max) {
      return true;
    } else if (sols.t2 >= t_min && sols.t2 <= t_max) {
      return true;
    }
  }
  return false;
}
// returns the intensity of the light
float compute_lighting(Point3 *pt, Point3 *normal, Point3 *to_cam, int specular,
                       int8_t shapes_idx) {
  float intensity = 0.0f;
  Point3 light_vec;

  float t_max = -1;

  for (int i = 0; i < NUM_LIGHTS; i++) {

    // if ambient, simply add the light intensity
    if (lights[i].type == LIGHT_AMBIENT) {
      intensity += lights[i].intensity;
      continue;
    }
    // if point light, calculate vector from src to point
    else if (lights[i].type == LIGHT_POINT) {
      light_vec = sub_vec(&lights[i].vect, pt);
      t_max = 1;
    }
    // Otherwise, do select parallel ray
    else {
      light_vec = lights[i].vect;
      t_max = INFINITY;
    }

    // diffuse lighting
    float n_dot_l = dot(normal, &light_vec);
    float len_l = sqrtf(dot(&light_vec, &light_vec));

    if (n_dot_l > 0) {
      // Shadow Check (only if normal object is in direction of light)
      // any_inersection takes a second point on the ray, not a direction
      if (any_intersection_shadow(&light_vec, pt, 0.001, t_max, shapes_idx))
        continue;
      // otherwise add effect of lighting
      intensity += lights[i].intensity * n_dot_l / len_l;

      // specular lighting
      if (specular != -1) {

        Point3 reflect_vec = reflect_ray(&light_vec, normal);

        float r_dot_v = dot(&reflect_vec, to_cam);

        if (r_dot_v > 0) {
          float len_r = sqrtf(dot(&reflect_vec, &reflect_vec));
          float len_v = sqrtf(dot(to_cam, to_cam));

          float cos_alpha = r_dot_v / (len_r * len_v);

          intensity += lights[i].intensity * spec_approx(cos_alpha, specular);
        }
      }
    }
  }
  return intensity;
}

RGB trace_ray(Point3 *ov_ptr, Point3 *cam_ptr, float t_min, float t_max,
              int recursion_depth) {

  // ======================================
  // Compute local contribution from sphere
  // ======================================

  // find nearest intersection with the camera
  SphereTimePair closest = closest_intersection(ov_ptr, cam_ptr, t_min, t_max);

  int8_t closest_sphere_idx = closest.idx;
  float closest_t = closest.t;

  if (closest_sphere_idx == -1) {
    return DARK;
  } else {

    Sphere *closest_sphere = &spheres[closest_sphere_idx];
    Point3 vo = scalar_mul(ov_ptr, -1);

    Point3 ov_scaled = scalar_mul(ov_ptr, closest_t);
    Point3 sphere_pt = add_vec(cam_ptr, &ov_scaled);

    Point3 norm_unscaled = sub_vec(&sphere_pt, &closest_sphere->center);
    float norm_mag_scalar = 1 / sqrtf(dot(&norm_unscaled, &norm_unscaled));
    Point3 norm = scalar_mul(&norm_unscaled, norm_mag_scalar);

    // start secondary rays slightly off the surface (avoids self-hits)
    Point3 bias = scalar_mul(&norm, SURFACE_BIAS);
    Point3 start_pt = add_vec(&sphere_pt, &bias);

    float intensity = compute_lighting(
        &start_pt, &norm, &vo, closest_sphere->specular, closest_sphere_idx);

    float local_red_comp = closest_sphere->color[RED_POS] / 255.0f * intensity;

    float local_green_comp =
        closest_sphere->color[GREEN_POS] / 255.0f * intensity;

    float local_blue_comp =
        closest_sphere->color[BLUE_POS] / 255.0f * intensity;

    // ======================================
    // Compute mirror effect contribution
    // ======================================

    float r = closest_sphere->reflectivity;

    if (recursion_depth <= 0 || r <= 0)
      return ((RGB){local_red_comp, local_green_comp, local_blue_comp});

    // Compute reflected color
    Point3 reflected_ray = reflect_ray(&vo, &norm);
    RGB reflected_color = trace_ray(&reflected_ray, &start_pt, 0.0001, INFINITY,
                                    recursion_depth - 1);

    float comb_red_comp =
        local_red_comp * (1 - r) + reflected_color.color[0] * r;

    float comb_green_comp =
        local_green_comp * (1 - r) + reflected_color.color[1] * r;

    float comb_blue_comp =
        local_blue_comp * (1 - r) + reflected_color.color[2] * r;

    return ((RGB){comb_red_comp, comb_green_comp, comb_blue_comp});
  }
}

// Wraps the ray tracing of a singular pixel
uint32_t tracePixel(int x, int y) {
  Point3 vport_coords = canvas_to_viewport(x, y);
  Point3 cam_to_scrn_vec = sub_vec(&vport_coords, &camera);
  RGB split_color =
      trace_ray(&cam_to_scrn_vec, &camera, 1, INFINITY, REFLECTION_RECURSION);
  uint32_t color =
      RGB888(to_byte(split_color.color[0]), to_byte(split_color.color[1]),
             to_byte(split_color.color[2]));
  return color;
}

// Wrap ray tracing of row for multicore processing
void drawRowsMultiCore(int row, int core_id) {
  // Record frame ID and row ID, then calculate and record pixel information
  row_packet[core_id].frame_id = render_frame_id;
  row_packet[core_id].row = row;

  for (int x = 0; x < FRAME_W; x++) {
    row_packet[core_id].pixels[x] = tracePixel(x, row);
  }
}

// -------------------------------------------------------------
//                          Protothreads
// -------------------------------------------------------------

// Recieve a rendering assignment from the host
static PT_THREAD(protothread_receive(struct pt *pt)) {
  // Begin thread
  PT_BEGIN(pt);

  static udp_msg_t msg;
  static frame_msg_t packet;

  while (1) {
    // Wait on incoming packet
    PT_YIELD_UNTIL(pt, queue_try_remove(&rx_queue, &msg));

    if (msg.len == sizeof(frame_msg_t)) {
      // Copy the message data into the packet struct
      memcpy(&packet, msg.data, sizeof(packet));

      // Update global rendering variables
      if (packet.type == 1 && !new_packet && packet.stride <= MAX_WORKERS &&
          packet.stride > 0 && packet.start < packet.stride) {

        // Update global row assignments
        render_frame_id = packet.frame_id;
        render_start = packet.start;
        render_stride = packet.stride;

        // Update global camera position
        camera.x = packet.x;
        camera.y = packet.y;
        camera.z = packet.z;

        // Update global camera orientation
        set_camera_rotation(packet.yaw, packet.pitch);

        // Update ambient light intensity
        lights[0].intensity = packet.ambient_light;

        // Update reflectivity of green sphere
        spheres[1].reflectivity = packet.reflect;

        // Update specular exponent of red sphere
        spheres[0].specular = packet.specular;

        // Set flag high so that rendering can begin
        new_packet = true;
      }
    }
    PT_YIELD(pt);
  }

  // End thread
  PT_END(pt);
}

// Send a packet to the host
static PT_THREAD(protothread_send(struct pt *pt)) {
  // Begin thread
  PT_BEGIN(pt);

  static row_packet_t packet;

  while (1) {

    // Wait for a completed row packet from either core
    PT_YIELD_UNTIL(pt, queue_try_remove(&tx_queue, &packet));

    // Transmit completed row packet to host
    send_udp_message(&host_ip_addr, host_ip_port, &packet, sizeof(packet));

    PT_YIELD(pt);
  }

  // End thread
  PT_END(pt);
}

// Draw on core 0
static PT_THREAD(protothread_draw(struct pt *pt)) {
  PT_BEGIN(pt);

  static int y = 0;

  while (1) {

    // Wait for a rendering assignment
    PT_YIELD_UNTIL(pt, new_packet);

    // Signal core 1 to begin rendering its assigned rows
    PT_SEM_SDK_SIGNAL(pt, &core1_start);

    for (y = render_start; y < FRAME_H; y += 2 * render_stride) {

      // Render all pixels in an assigned row
      drawRowsMultiCore(y, 0);

      // Enqueue completed row packet
      PT_YIELD_UNTIL(pt, queue_try_add(&tx_queue, &row_packet[0]));

      PT_YIELD(pt);
    }

    // Wait for core 1 to finish rendering its assigned rows
    PT_SEM_SDK_WAIT(pt, &core1_done);

    // Return to idle
    new_packet = false;
  }

  PT_END(pt);
} // draw thread (Core 0)

// Draw on core 1
static PT_THREAD(protothread_draw1(struct pt *pt)) {
  PT_BEGIN(pt);

  static int y = 0;

  while (1) {

    // Wait for core 0 to signal the beginning of rendering
    PT_SEM_SDK_WAIT(pt, &core1_start);

    for (y = render_start + render_stride; y < FRAME_H;
         y += 2 * render_stride) {

      // Render all pixels in an assigned row
      drawRowsMultiCore(y, 1);

      // Enqueue completed row packet
      PT_YIELD_UNTIL(pt, queue_try_add(&tx_queue, &row_packet[1]));

      PT_YIELD(pt);
    }

    // Signal to core 0 that all assigned rows are complete
    PT_SEM_SDK_SIGNAL(pt, &core1_done);
  }

  PT_END(pt);
} // draw thread (Core 1)

// Core 1 Main
void core1_main() {
  // Add animation thread
  pt_add_thread(protothread_draw1);
  // Start the scheduler
  pt_schedule_start;
}

// Core 0 Main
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

  // Initialize debug GPIO pin
  gpio_set_dir(DEBUG_GPIO, GPIO_IN);
  gpio_pull_up(DEBUG_GPIO);

  // set default camera position across both cores
  set_camera_rotation(PI / 32, -PI / 32); // default angle

  // Initialize multicore synchronization
  sem_init(&core1_start, 0, 1);
  sem_init(&core1_done, 0, 1);

  // Initialize semaphore and RX queue
  queue_init(&rx_queue, sizeof(udp_msg_t),
             4); // for processing startup messages from host
  queue_init(&tx_queue, sizeof(row_packet_t),
             4); // for sending completed row packets to host

  // Initialize second core
  multicore_reset_core1();
  multicore_launch_core1(&core1_main);

  // UDP receive ISR init (locks lwIP internally)
  udpecho_raw_init();

  // automatically discover workers
  acknowledge_host();

  // acknowledge host
  printf("=========WORKER========\n");
  printf("Found host at %s:%u\n", ipaddr_ntoa(&host_ip_addr), host_ip_port);
  printf("=======================\n");

  // add threads
  pt_add_thread(protothread_draw);
  pt_add_thread(protothread_send);
  pt_add_thread(protothread_receive);

  // start scheduler
  pt_schedule_start;
}

// Copyright (c) 2024 Raspberry Pi (Trading) Ltd.
//
// DVI output using the HSTX command expander and TMDS encoder.
//
// 24-BIT COLOR VERSION
//   Framebuffer: 320 x 240 pixels, one 32-bit word per pixel (0x00RRGGBB).
//   Output:      640 x 480 DVI. Every pixel is sent twice horizontally (by the
//                HSTX encoder) and every row is sent twice vertically (by the
//                DMA interrupt handler), so the picture fills the screen.
//   Memory:      320 * 240 * 4 = 307,200 bytes.
//
// Based on the Raspberry Pi HSTX DVI example and Bruce Land's
// DVIinit_640x480x8_v1.h. Wiring: Pico DVI Sock on GPIO 12-19.
//
// Changes ported from Bruce Land's newer 640x480x8 driver (for LWIP/WiFi):
//   - both DMA channels set to high priority, so WiFi DMA can't delay HSTX
//   - DMA interrupt raised to the highest priority, so WiFi interrupts can't
//     delay reprogramming the next scanline
//   - HSTX pins at 12 mA drive strength and fast slew rate

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/structs/hstx_ctrl.h"
#include "hardware/structs/hstx_fifo.h"
#include "hardware/structs/sio.h"
#include "pico/multicore.h"
#include "pico/sem.h"
#include "pico/stdlib.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ----------------------------------------------------------------------------
// Framebuffer

#define FB_W 320
#define FB_H 240

uint32_t framebuf[FB_W * FB_H] __attribute__((aligned(16)));

// Pack 8-bit red, green, blue (0-255 each) into one framebuffer word.
#define RGB888(r, g, b)                                                        \
  ((((uint32_t)(r) & 0xffu) << 16) | (((uint32_t)(g) & 0xffu) << 8) |          \
   ((uint32_t)(b) & 0xffu))

uint32_t sys_clock_actual;

// ----------------------------------------------------------------------------
// DVI constants

#define TMDS_CTRL_00 0x354u
#define TMDS_CTRL_01 0x0abu
#define TMDS_CTRL_10 0x154u
#define TMDS_CTRL_11 0x2abu

#define SYNC_V0_H0 (TMDS_CTRL_00 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V0_H1 (TMDS_CTRL_01 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H0 (TMDS_CTRL_10 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H1 (TMDS_CTRL_11 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))

#define MODE_H_SYNC_POLARITY 0
#define MODE_H_FRONT_PORCH 16
#define MODE_H_SYNC_WIDTH 96
#define MODE_H_BACK_PORCH 48
#define MODE_H_ACTIVE_PIXELS 640

#define MODE_V_SYNC_POLARITY 0
#define MODE_V_FRONT_PORCH 10
#define MODE_V_SYNC_WIDTH 2
#define MODE_V_BACK_PORCH 33
#define MODE_V_ACTIVE_LINES 480

#define MODE_H_TOTAL_PIXELS                                                    \
  (MODE_H_FRONT_PORCH + MODE_H_SYNC_WIDTH + MODE_H_BACK_PORCH +                \
   MODE_H_ACTIVE_PIXELS)
#define MODE_V_TOTAL_LINES                                                     \
  (MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH + MODE_V_BACK_PORCH +                \
   MODE_V_ACTIVE_LINES)

#define HSTX_CMD_RAW (0x0u << 12)
#define HSTX_CMD_RAW_REPEAT (0x1u << 12)
#define HSTX_CMD_TMDS (0x2u << 12)
#define HSTX_CMD_TMDS_REPEAT (0x3u << 12)
#define HSTX_CMD_NOP (0xfu << 12)

// ----------------------------------------------------------------------------
// HSTX command lists
// Note: the "HSTX_CMD_TMDS | 640" at the end of vactive_line counts OUTPUT
// pixels, not 32-bit words, so it stays 640 even though we now send 320 words.

static uint32_t vblank_line_vsync_off[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V1_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V1_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS),
    SYNC_V1_H1,
    HSTX_CMD_NOP};

static uint32_t vblank_line_vsync_on[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V0_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V0_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS),
    SYNC_V0_H1,
    HSTX_CMD_NOP};

static uint32_t vactive_line[] = {HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
                                  SYNC_V1_H1,
                                  HSTX_CMD_NOP,
                                  HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
                                  SYNC_V1_H0,
                                  HSTX_CMD_NOP,
                                  HSTX_CMD_RAW_REPEAT | MODE_H_BACK_PORCH,
                                  SYNC_V1_H1,
                                  HSTX_CMD_TMDS | MODE_H_ACTIVE_PIXELS};

// ----------------------------------------------------------------------------
// DMA logic

static int DMACH_PING = -1;
static int DMACH_PONG = -1;
static bool dvi_initialized = false;

static bool dma_pong = false;
static uint v_scanline = 2;

#define scr_start_line 500
#define hstx_clk 150000000
static bool vactive_cmdlist_posted = false;

int start_frame;

// Counts interrupts that arrived too late: the other channel had already
// finished too, so the channel we reload may have restarted with stale
// settings (which breaks the video timing).
volatile uint32_t dvi_late = 0;

void __scratch_x("") dma_irq_handler() {
  uint ch_num = dma_pong ? DMACH_PONG : DMACH_PING;
  uint other_ch = dma_pong ? DMACH_PING : DMACH_PONG;
  if (dma_channel_get_irq0_status(other_ch))
    dvi_late++;
  if (!dma_channel_get_irq0_status(ch_num))
    return;
  dma_channel_hw_t *ch = &dma_hw->ch[ch_num];
  dma_channel_acknowledge_irq0(ch_num);
  dma_pong = !dma_pong;

  if (v_scanline >= MODE_V_FRONT_PORCH &&
      v_scanline < (MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH)) {
    ch->read_addr = (uintptr_t)vblank_line_vsync_on;
    ch->transfer_count = count_of(vblank_line_vsync_on);
  } else if (v_scanline <
             MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH + MODE_V_BACK_PORCH) {
    ch->read_addr = (uintptr_t)vblank_line_vsync_off;
    ch->transfer_count = count_of(vblank_line_vsync_off);
  } else if (!vactive_cmdlist_posted) {
    ch->read_addr = (uintptr_t)vactive_line;
    ch->transfer_count = count_of(vactive_line);
    vactive_cmdlist_posted = true;
  } else {
    // Screen line 0..479 -> framebuffer row 0..239 (each row is
    // sent for two consecutive screen lines = vertical doubling).
    // One row is FB_W (320) 32-bit words; the HSTX turns those into 640 pixels.
    uint screen_line = v_scanline - (MODE_V_TOTAL_LINES - MODE_V_ACTIVE_LINES);
    ch->read_addr = (uintptr_t)&framebuf[(screen_line >> 1) * FB_W];
    ch->transfer_count = FB_W;
    vactive_cmdlist_posted = false;
  }

  if (!vactive_cmdlist_posted) {
    if (v_scanline == scr_start_line)
      start_frame = true;
    v_scanline = (v_scanline + 1) % MODE_V_TOTAL_LINES;
  }
}

// ----------------------------------------------------------------------------
// Initialization

void DVIinit(void) {
  if (dvi_initialized)
    panic("DVIinit called more than once");
  if (irq_get_exclusive_handler(DMA_IRQ_0) != NULL ||
      irq_has_shared_handler(DMA_IRQ_0))
    panic("DVI needs exclusive DMA_IRQ_0; a handler already exists");

  DMACH_PING = dma_claim_unused_channel(true);
  DMACH_PONG = dma_claim_unused_channel(true);
  dvi_initialized = true;

  clock_configure(clk_hstx, 0, CLOCKS_CLK_HSTX_CTRL_AUXSRC_VALUE_CLK_SYS,
                  sys_clock_actual, hstx_clk);

  // TMDS encoder reads 8 bits per color from a 0x00RRGGBB word.
  // For each lane, NBITS = (number of bits - 1), and ROT = how far to rotate
  // the word right so that color's top bit lands on bit 7.
  //   Lane 2 = red   = bits 23..16 -> rotate right 16
  //   Lane 1 = green = bits 15..8  -> rotate right 8
  //   Lane 0 = blue  = bits  7..0  -> rotate right 0
  hstx_ctrl_hw->expand_tmds = 7 << HSTX_CTRL_EXPAND_TMDS_L2_NBITS_LSB |
                              16 << HSTX_CTRL_EXPAND_TMDS_L2_ROT_LSB |
                              7 << HSTX_CTRL_EXPAND_TMDS_L1_NBITS_LSB |
                              8 << HSTX_CTRL_EXPAND_TMDS_L1_ROT_LSB |
                              7 << HSTX_CTRL_EXPAND_TMDS_L0_NBITS_LSB |
                              0 << HSTX_CTRL_EXPAND_TMDS_L0_ROT_LSB;

  // Encode each 32-bit word twice (ENC_N_SHIFTS = 2) without shifting
  // it in between (ENC_SHIFT = 0) -> every pixel appears twice horizontally.
  hstx_ctrl_hw->expand_shift = 2 << HSTX_CTRL_EXPAND_SHIFT_ENC_N_SHIFTS_LSB |
                               0 << HSTX_CTRL_EXPAND_SHIFT_ENC_SHIFT_LSB |
                               1 << HSTX_CTRL_EXPAND_SHIFT_RAW_N_SHIFTS_LSB |
                               0 << HSTX_CTRL_EXPAND_SHIFT_RAW_SHIFT_LSB;

  hstx_ctrl_hw->csr = 0;
  hstx_ctrl_hw->csr = HSTX_CTRL_CSR_EXPAND_EN_BITS |
                      5u << HSTX_CTRL_CSR_CLKDIV_LSB |
                      5u << HSTX_CTRL_CSR_N_SHIFTS_LSB |
                      2u << HSTX_CTRL_CSR_SHIFT_LSB | HSTX_CTRL_CSR_EN_BITS;

  // HSTX outputs 0 through 7 appear on GPIO 12 through 19.
  //   GP12 D0+  GP13 D0-
  //   GP14 CK+  GP15 CK-
  //   GP16 D2+  GP17 D2-
  //   GP18 D1+  GP19 D1-
  hstx_ctrl_hw->bit[2] = HSTX_CTRL_BIT0_CLK_BITS;
  hstx_ctrl_hw->bit[3] = HSTX_CTRL_BIT0_CLK_BITS | HSTX_CTRL_BIT0_INV_BITS;
  for (uint lane = 0; lane < 3; ++lane) {
    static const int lane_to_output_bit[3] = {0, 6, 4};
    int bit = lane_to_output_bit[lane];
    uint32_t lane_data_sel_bits = (lane * 10) << HSTX_CTRL_BIT0_SEL_P_LSB |
                                  (lane * 10 + 1) << HSTX_CTRL_BIT0_SEL_N_LSB;
    hstx_ctrl_hw->bit[bit] = lane_data_sel_bits;
    hstx_ctrl_hw->bit[bit + 1] = lane_data_sel_bits | HSTX_CTRL_BIT0_INV_BITS;
  }

  for (int i = 12; i <= 19; ++i) {
    gpio_set_function(i, 0); // HSTX
    // stronger, sharper edges for a cleaner signal in noisy environments
    gpio_set_drive_strength(i, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(i, GPIO_SLEW_RATE_FAST);
  }

  dma_channel_config c;
  c = dma_channel_get_default_config(DMACH_PING);
  channel_config_set_chain_to(&c, DMACH_PONG);
  channel_config_set_dreq(&c, DREQ_HSTX);
  channel_config_set_high_priority(&c, true); // ahead of WiFi DMA
  dma_channel_configure(DMACH_PING, &c, &hstx_fifo_hw->fifo,
                        vblank_line_vsync_off, count_of(vblank_line_vsync_off),
                        false);
  c = dma_channel_get_default_config(DMACH_PONG);
  channel_config_set_chain_to(&c, DMACH_PING);
  channel_config_set_dreq(&c, DREQ_HSTX);
  channel_config_set_high_priority(&c, true); // ahead of WiFi DMA
  dma_channel_configure(DMACH_PONG, &c, &hstx_fifo_hw->fifo,
                        vblank_line_vsync_off, count_of(vblank_line_vsync_off),
                        false);

  dma_channel_acknowledge_irq0(DMACH_PING);
  dma_channel_acknowledge_irq0(DMACH_PONG);
  irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
  // preempt other interrupts (e.g. WiFi) so scanlines are never late
  irq_set_priority(DMA_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
  dma_channel_set_irq0_enabled(DMACH_PING, true);
  dma_channel_set_irq0_enabled(DMACH_PONG, true);
  irq_set_enabled(DMA_IRQ_0, true);

  bus_ctrl_hw->priority =
      BUSCTRL_BUS_PRIORITY_DMA_W_BITS | BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

  dma_channel_start(DMACH_PING);
}

// ----------------------------------------------------------------------------
// Drawing routines: 320x240 bounds, colors are uint32_t RGB888.

static inline void drawPixel(int x, int y, uint32_t color) {
  if (x < 0 || x >= FB_W || y < 0 || y >= FB_H)
    return;
  framebuf[y * FB_W + x] = color;
}

void fillScreen(uint32_t color) {
  for (int i = 0; i < FB_W * FB_H; i++)
    framebuf[i] = color;
}

void drawHLine(int x, int y, int w, uint32_t color) {
  for (int i = 0; i < w; i++)
    drawPixel(x + i, y, color);
}

void drawVLine(int x, int y, int h, uint32_t color) {
  for (int i = 0; i < h; i++)
    drawPixel(x, y + i, color);
}

void fillRect(int x, int y, int w, int h, uint32_t color) {
  for (int j = 0; j < h; j++)
    drawHLine(x, y + j, w, color);
}

void drawRect(int x, int y, int w, int h, uint32_t color) {
  drawHLine(x, y, w, color);
  drawHLine(x, y + h - 1, w, color);
  drawVLine(x, y, h, color);
  drawVLine(x + w - 1, y, h, color);
}

// Bresenham line
void drawLine(int x0, int y0, int x1, int y1, uint32_t color) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  while (1) {
    drawPixel(x0, y0, color);
    if (x0 == x1 && y0 == y1)
      break;
    int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

void drawCircle(int x0, int y0, int r, uint32_t color) {
  int f = 1 - r, ddF_x = 1, ddF_y = -2 * r, x = 0, y = r;
  drawPixel(x0, y0 + r, color);
  drawPixel(x0, y0 - r, color);
  drawPixel(x0 + r, y0, color);
  drawPixel(x0 - r, y0, color);
  while (x < y) {
    if (f >= 0) {
      y--;
      ddF_y += 2;
      f += ddF_y;
    }
    x++;
    ddF_x += 2;
    f += ddF_x;
    drawPixel(x0 + x, y0 + y, color);
    drawPixel(x0 - x, y0 + y, color);
    drawPixel(x0 + x, y0 - y, color);
    drawPixel(x0 - x, y0 - y, color);
    drawPixel(x0 + y, y0 + x, color);
    drawPixel(x0 - y, y0 + x, color);
    drawPixel(x0 + y, y0 - x, color);
    drawPixel(x0 - y, y0 - x, color);
  }
}

// HSV (h 0-360, s and v 0-1) to RGB888.
uint32_t hsv2rgb(float h, float s, float v) {
  float C = v * s;
  float X = C * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f));
  float m = v - C, rp = 0, gp = 0, bp = 0;
  if (h < 60) {
    rp = C;
    gp = X;
  } else if (h < 120) {
    rp = X;
    gp = C;
  } else if (h < 180) {
    gp = C;
    bp = X;
  } else if (h < 240) {
    gp = X;
    bp = C;
  } else if (h < 300) {
    rp = X;
    bp = C;
  } else if (h < 360) {
    rp = C;
    bp = X;
  }
  return RGB888((uint8_t)((rp + m) * 255), (uint8_t)((gp + m) * 255),
                (uint8_t)((bp + m) * 255));
}

/*
 * Electgpl - ESP32-C5-Touch-LCD-3.5 (Waveshare) - RF SPECTRUM + WATERFALL, the C5 radio used as an SDR   v0.1
 *
 *  EXPERIMENTAL. Receive only. Raw I/Q is taken from the Wi-Fi receiver with the undocumented "dump engine"
 *  found by the ESPARGOS team (ESP-SDR, https://github.com/ESPARGOS/esp-sdr). The capture sequence below is
 *  the register sequence of the vendor RF-test routine adctrig() (selector 0), written out as plain register
 *  writes because the Arduino core does not ship librftest.a. Checked against the libphy.a of esp32 core
 *  3.3.10 (ESP-IDF v5.5.4); other core versions may need another look.
 *
 *  What it shows
 *    2.4G : sweep 2400-2496 MHz   (3 captures of 32 MHz)
 *    5.8G : sweep 5650-5938 MHz   (9 captures)  - DJI / FPV band
 *    5G   : sweep 5150-5918 MHz   (24 captures) - whole 5 GHz band
 *    ZOOM : one capture, 32 MHz or 16 MHz wide, at any centre frequency (tap the plot, then < and >)
 *  Controls
 *    tap the spectrum or the waterfall = ZOOM at that frequency      ZOOM again = 32 <-> 16 MHz span
 *    <  >   = retune (ZOOM) or previous / next view                  BOOT button = next view
 *    AGC    = hardware AGC -> manual gain index (max, max-8, ...) -> AGC     HOLD = freeze the picture
 *  Reading the screen
 *    info row  : view, sample rate, "g lo-hi" = RX gain indices found in the last capture, "err" = failed captures
 *    spectrum  : strongest level per column during the sweep (max-hold), white dots = peak hold (falls 10 dB/s)
 *    scale     : dBFS (0 = ADC full scale), re-centred on the noise floor (15th percentile); NOT calibrated dBm
 *    status row: strongest column, its level, dB above the floor, sweeps per second
 *
 *  How a capture works (one "snapshot", 100-400 us of RF every few milliseconds, NOT continuous):
 *    1. Wi-Fi is started only to power and calibrate the PHY (mode NULL + promiscuous). The sketch never
 *       transmits on purpose; the PHY's own start-up calibration can emit a short tone, as in any Wi-Fi start.
 *       phy_set_chanfreq() then tunes the LO to any MHz in 2.2-2.7 / 4.8-6.0 GHz.
 *    2. The dump engine copies ADC samples into a FIXED SRAM bank: 0x40820000-0x4083FFFF, data at 0x40830000,
 *       one 32-bit word per sample: I = bits 0-9, -Q = bits 10-19 (signed), RX gain index = bits 20-27.
 *    3. While the engine owns the bank the CPU cannot use ANY byte of it. So:
 *         - at boot, before anything else allocates, the heap part of the bank is taken with one malloc and
 *           never freed (nothing with DMA, e.g. Wi-Fi buffers, can land there);
 *         - the few hundred microseconds of the capture run with interrupts globally disabled inside a small
 *           assembly routine that touches registers only (no stack, no variables), because this sketch's own
 *           .data/.bss reach into the lower half of that bank.
 *       This is why the SDR is a separate sketch: in the 23-app launcher (v12) the static data ends at
 *       0x4083E260, on top of the capture buffer.
 *
 * Toolchain: esp32 by Espressif 3.3.10 (ESP-IDF v5.5.4), board "ESP32C5 Dev Module"
 * Options  : USB CDC On Boot = Enabled  |  PSRAM = Enabled (REQUIRED)  |  Partition = Huge APP (or any >= 1.2 MB app)
 * Files    : C5_SDR_Spectrum.ino, font8x13.h (same file as the v12 project, public domain)
 *
 * License  : GPL-3.0-or-later (the capture method and constants come from ESP-SDR, GPL-3.0).
 *            Board bring-up, ST7796 / FT6336 / AXP2101 / CH32V006 code taken from C5_LCD35_Electgpl_v12.
 */
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <algorithm>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "soc/soc.h"
#include "esp_private/phy.h"               // phy_get_lock()
#include "esp_private/esp_modem_clock.h"   // modem_clock_module_enable()
#include "font8x13.h"

// ================================ CONFIGURATION ================================
static const int      PIN_I2C_SDA   = 27;
static const int      PIN_I2C_SCL   = 26;
static const uint32_t I2C_FREQ_HZ   = 400000;
static const int      PIN_SPI_SCLK  = 6;
static const int      PIN_SPI_MOSI  = 7;
static const int      PIN_SPI_MISO  = 2;
static const int      PIN_LCD_CS    = 8;
static const int      PIN_LCD_DC    = 5;
static const int      PIN_SD_CS     = 9;
static const uint32_t LCD_SPI_HZ    = 40000000;
static const uint16_t LCD_W = 320, LCD_H = 480;
static const uint8_t  LCD_MADCTL    = 0x48;
static const bool     LCD_INVERT    = true;
static const int      PIN_TP_INT    = 3;
static const int      PIN_BOOT      = 28;
static const uint8_t  A_EXIO = 0x24, A_AXP = 0x34, A_FT6336 = 0x38;
static const uint8_t  EXIO_REG_MODE = 0x02, EXIO_REG_OUT = 0x03, EXIO_REG_PWM = 0x05;
static const uint8_t  EXIO_RST_MASK = 0x03, EXIO_PA_BIT = 5;
static const uint8_t  BACKLIGHT_PCT = 100;

// SDR: fixed addresses of the ESP32-C5 dump engine (names are ours / ESP-SDR's, nothing here is documented)
static const uintptr_t SDR_BANK_LO = 0x40820000u;      // bank handed to the engine: 0x40820000..0x4083FFFF
static const uintptr_t SDR_BUF     = 0x40830000u;      // samples are written here (upper half, 64 KiB)
static const uintptr_t SDR_BANK_HI = 0x40840000u;
static const uint32_t  SDR_MAX_WORDS = 16380;
static const uint32_t  SDR_MARK = 0xa5a0055au, SDR_SENT = 0x5a5aa5a5u;
static const uint32_t  REG_SRAM_OWNER = 0x60095004u;   // bits 8-11 = bank, bit 16 = upper half
static const uint32_t  REG_DUMP_CTRL  = 0x600a9004u;   // b0-16 words, b18 done, b19 trigger, b31 enable
static const uint32_t  REG_DUMP_MODE  = 0x600a9008u;   // b17-20 source (15 = ADC I/Q), b21-23 rate code
static const uint32_t  REG_DUMP_LANES = 0x600a9018u;   // four 6-bit lane selectors + b24
static const uint32_t  REG_RX_GAIN    = 0x600a702cu;   // b8-14 max index, b23 force, b24-31 forced index
static const int       SWEEP_WORDS = 4096;             // samples per step in the sweep views ( 8 FFTs, 102 us)
static const int       ZOOM_WORDS  = 8192;             // samples per capture in ZOOM         (16 FFTs)
static const float     DB_RANGE    = 60.0f;            // vertical span of the plot
static const float     DBFS_OFFSET = 126.43f;          // 10*log10 of a full-scale tone after the FFT scaling
// ==============================================================================

// Types used as function parameters must be declared before the first function (Arduino prototype generator)
struct Button { int16_t x, y, w, h; const char *label; };
struct View   { const char *name; uint16_t f0, f1; };

#define C_BLACK   0x0000
#define C_WHITE   0xFFFF
#define C_RED     0xF800
#define C_GREEN   0x07E0
#define C_BLUE    0x435F
#define C_YELLOW  0xFFE0
#define C_CYAN    0x07FF
#define C_ORANGE  0xFD20
#define C_GRAY    0x8410
#define C_DGRAY   0x2104
#define C_BG      0x0841
#define C_ACCENT  0xFC60
#define C_BRAND_E 0xF800

// ================================= I2C helpers ================================
static bool i2cPresent(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
static bool i2cW8(uint8_t a, uint8_t r, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0;
}
static bool i2cRd(uint8_t a, uint8_t r, uint8_t *b, size_t n) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)a, (int)n) != n) return false;
  for (size_t i = 0; i < n; i++) b[i] = (uint8_t)Wire.read();
  return true;
}
static int i2cR8(uint8_t a, uint8_t r) { uint8_t v; return i2cRd(a, r, &v, 1) ? v : -1; }

// ============================ CH32V006 / AXP2101 ===============================
static bool exioOk = false, axpOk = false, touchOk = false;
static bool backlightSet(uint8_t pct) {
  if (pct > 100) pct = 100;
  return i2cW8(A_EXIO, EXIO_REG_PWM, (uint8_t)((uint16_t)pct * 255U / 100U));
}
static bool exioInit() {                                   // LCD / touch reset; speaker amplifier stays off
  const uint8_t dir = EXIO_RST_MASK | (1U << EXIO_PA_BIT);
  bool ok = i2cW8(A_EXIO, EXIO_REG_MODE, 0xFF) && i2cW8(A_EXIO, EXIO_REG_OUT, 0) &&
            i2cW8(A_EXIO, EXIO_REG_PWM, 0) && i2cW8(A_EXIO, EXIO_REG_MODE, dir);
  if (!ok) return false;
  ok  = i2cW8(A_EXIO, EXIO_REG_OUT, EXIO_RST_MASK); delay(50);
  ok &= i2cW8(A_EXIO, EXIO_REG_OUT, 0);             delay(50);
  ok &= i2cW8(A_EXIO, EXIO_REG_OUT, EXIO_RST_MASK); delay(200);
  return ok;
}
static bool axpLdo(uint8_t volReg, uint8_t enBit, uint16_t mV) {
  int v = i2cR8(A_AXP, volReg), e = i2cR8(A_AXP, 0x90);
  if (v < 0 || e < 0) return false;
  return i2cW8(A_AXP, volReg, (uint8_t)((v & 0xE0) | ((mV - 500) / 100))) && i2cW8(A_AXP, 0x90, (uint8_t)(e | (1U << enBit)));
}
static bool axpInit() {                                    // same rails as the v12 firmware
  bool ok = axpLdo(0x92, 0, 3300) && axpLdo(0x93, 1, 3300) && axpLdo(0x95, 3, 1800) && axpLdo(0x97, 5, 2800);
  int adc = i2cR8(A_AXP, 0x30), det = i2cR8(A_AXP, 0x68);
  ok &= adc >= 0 && i2cW8(A_AXP, 0x30, (uint8_t)(adc | 0x1D));
  ok &= det >= 0 && i2cW8(A_AXP, 0x68, (uint8_t)(det | 0x01));
  delay(20);
  return ok;
}

// =================================== ST7796 ===================================
static SPISettings lcdSpi(LCD_SPI_HZ, MSBFIRST, SPI_MODE0);
static uint8_t lineBuf[LCD_W * 2];
static uint8_t glyphBuf[2 * (FONT_W * 3) * (FONT_H * 3)];
static inline uint16_t be16(uint16_t c) { return (uint16_t)((c >> 8) | (c << 8)); }
static inline void lcdCmdRaw(uint8_t c) { digitalWrite(PIN_LCD_DC, LOW); SPI.transfer(c); digitalWrite(PIN_LCD_DC, HIGH); }
static void lcdCmd(uint8_t c, const uint8_t *d = nullptr, size_t n = 0) {
  SPI.beginTransaction(lcdSpi); digitalWrite(PIN_LCD_CS, LOW);
  lcdCmdRaw(c); if (n) SPI.writeBytes(d, n);
  digitalWrite(PIN_LCD_CS, HIGH); SPI.endTransaction();
}
static void lcdInit() {                                    // ST7796 sequence of the Waveshare IDF BSP
  lcdCmd(0x01); delay(120); lcdCmd(0x11); delay(120);
  { uint8_t d[] = {LCD_MADCTL}; lcdCmd(0x36, d, 1); }
  { uint8_t d[] = {0x55}; lcdCmd(0x3A, d, 1); }
  { uint8_t d[] = {0xC3}; lcdCmd(0xF0, d, 1); }
  { uint8_t d[] = {0x96}; lcdCmd(0xF0, d, 1); }
  { uint8_t d[] = {0x01}; lcdCmd(0xB4, d, 1); }
  { uint8_t d[] = {0xC6}; lcdCmd(0xB7, d, 1); }
  { uint8_t d[] = {0x40,0x8A,0x00,0x00,0x29,0x19,0xA5,0x33}; lcdCmd(0xE8, d, sizeof(d)); }
  { uint8_t d[] = {0x06}; lcdCmd(0xC1, d, 1); }
  { uint8_t d[] = {0xA7}; lcdCmd(0xC2, d, 1); }
  { uint8_t d[] = {0x18}; lcdCmd(0xC5, d, 1); }
  { uint8_t d[] = {0xF0,0x09,0x0B,0x06,0x04,0x15,0x2F,0x54,0x42,0x3C,0x17,0x14,0x18,0x1B}; lcdCmd(0xE0, d, sizeof(d)); }
  { uint8_t d[] = {0xF0,0x09,0x0B,0x06,0x04,0x03,0x2D,0x43,0x42,0x3B,0x16,0x14,0x17,0x1B}; lcdCmd(0xE1, d, sizeof(d)); }
  { uint8_t d[] = {0x3C}; lcdCmd(0xF0, d, 1); }
  { uint8_t d[] = {0x69}; lcdCmd(0xF0, d, 1); }
  lcdCmd(LCD_INVERT ? 0x21 : 0x20);
  lcdCmd(0x29); delay(20);
}
static inline void lcdWindowRaw(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  uint8_t ca[4] = {(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1};
  uint8_t ra[4] = {(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1};
  lcdCmdRaw(0x2A); SPI.writeBytes(ca, 4); lcdCmdRaw(0x2B); SPI.writeBytes(ra, 4); lcdCmdRaw(0x2C);
}
static void lcdBlit(int x, int y, int w, int h, const uint8_t *px) {
  if (x < 0 || y < 0 || w <= 0 || h <= 0 || x + w > LCD_W || y + h > LCD_H) return;
  SPI.beginTransaction(lcdSpi); digitalWrite(PIN_LCD_CS, LOW);
  lcdWindowRaw(x, y, x + w - 1, y + h - 1); SPI.writeBytes(px, (uint32_t)w * h * 2);
  digitalWrite(PIN_LCD_CS, HIGH); SPI.endTransaction();
}
static void lcdFill(int x, int y, int w, int h, uint16_t c) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_W) w = LCD_W - x;
  if (y + h > LCD_H) h = LCD_H - y;
  if (w <= 0 || h <= 0) return;
  for (int i = 0; i < w; i++) { lineBuf[2*i] = (uint8_t)(c >> 8); lineBuf[2*i+1] = (uint8_t)c; }
  SPI.beginTransaction(lcdSpi); digitalWrite(PIN_LCD_CS, LOW);
  lcdWindowRaw(x, y, x + w - 1, y + h - 1);
  for (int r = 0; r < h; r++) SPI.writeBytes(lineBuf, (uint32_t)w * 2);
  digitalWrite(PIN_LCD_CS, HIGH); SPI.endTransaction();
}
static void lcdRect(int x, int y, int w, int h, uint16_t c) {
  lcdFill(x, y, w, 1, c); lcdFill(x, y + h - 1, w, 1, c); lcdFill(x, y, 1, h, c); lcdFill(x + w - 1, y, 1, h, c);
}
static int drawCharWH(int x, int y, char ch, uint16_t fg, uint16_t bg, int cw, int chh) {   // any cell size <= 24x39
  if ((uint8_t)ch < FONT_FIRST || (uint8_t)ch > FONT_LAST) ch = '?';
  const uint8_t *g = font8x13[(uint8_t)ch - FONT_FIRST];
  uint8_t *p = glyphBuf;
  for (int oy = 0; oy < chh; oy++) {
    const uint8_t row = g[oy * FONT_H / chh];
    for (int ox = 0; ox < cw; ox++) {
      const uint16_t col = (row & (0x80 >> (ox * FONT_W / cw))) ? fg : bg;
      *p++ = (uint8_t)(col >> 8); *p++ = (uint8_t)col;
    }
  }
  lcdBlit(x, y, cw, chh, glyphBuf);
  return x + cw;
}
static int drawText(int x, int y, const char *s, uint16_t fg, uint16_t bg = C_BG, uint8_t sc = 1) {
  while (*s) x = drawCharWH(x, y, *s++, fg, bg, FONT_W * sc, FONT_H * sc);
  return x;
}
static int drawTextf(int x, int y, uint16_t fg, uint16_t bg, uint8_t sc, const char *fmt, ...)
    __attribute__((format(printf, 6, 7)));
static int drawTextf(int x, int y, uint16_t fg, uint16_t bg, uint8_t sc, const char *fmt, ...) {
  char b[48]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  return drawText(x, y, b, fg, bg, sc);
}
static void drawButton(const Button &b, bool on, uint16_t onColor, int cw = 12, int chh = 20) {
  const uint16_t bg = on ? onColor : C_DGRAY, fg = on ? C_BLACK : C_WHITE;
  lcdFill(b.x, b.y, b.w, b.h, bg);
  lcdRect(b.x, b.y, b.w, b.h, on ? C_WHITE : C_GRAY);
  int x = b.x + (b.w - (int)strlen(b.label) * cw) / 2;
  const int y = b.y + (b.h - chh) / 2;
  for (const char *c = b.label; *c; c++) x = drawCharWH(x, y, *c, fg, bg, cw, chh);
}
static bool hit(const Button &b, uint16_t x, uint16_t y) { return x >= b.x && x < b.x + b.w && y >= b.y && y < b.y + b.h; }
static bool touchRead(uint16_t &x, uint16_t &y) {          // FT6336
  uint8_t b[5];
  if (!i2cRd(A_FT6336, 0x02, b, 5)) return false;
  const uint8_t n = b[0] & 0x0F;
  if (n == 0 || n > 2) return false;
  const uint16_t rx = ((uint16_t)(b[1] & 0x0F) << 8) | b[2], ry = ((uint16_t)(b[3] & 0x0F) << 8) | b[4];
  if (rx >= LCD_W || ry >= LCD_H) return false;
  x = rx; y = ry; return true;
}

// ============================ SDR: memory bank reservation =====================
// Must run before anything else allocates (first statement of setup()). Takes [start of free heap or
// 0x40820000, 0x40840000) out of the heap for good and checks the result; on any surprise the SDR stays off.
static void *sdrBlock = nullptr;
static char  sdrErr[41] = "";
static bool sdrReserveBank() {
  const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  size_t len = heap_caps_get_largest_free_block(caps);
  void *p = nullptr;
  for (int i = 0; i < 8 && !p && len > 4096; i++) { p = heap_caps_malloc(len, caps); if (!p) len -= 64; }
  if (!p) { snprintf(sdrErr, sizeof(sdrErr), "no internal heap"); return false; }
  const uintptr_t a = (uintptr_t)p, e = a + len;           // biggest free block of internal RAM
  heap_caps_free(p);
  if (a > SDR_BUF - 64 || e < SDR_BANK_HI + 256) {         // buffer not inside it: static data too big, or heap moved
    snprintf(sdrErr, sizeof(sdrErr), "RAM %08lX-%08lX", (unsigned long)a, (unsigned long)e); return false;
  }
  void *pad = nullptr;                                     // keep the heap below the bank usable
  if (a + 512 < SDR_BANK_LO) {
    pad = heap_caps_malloc(SDR_BANK_LO - 128 - a, caps);
    if ((uintptr_t)pad != a) { if (pad) heap_caps_free(pad); snprintf(sdrErr, sizeof(sdrErr), "heap pad moved"); return false; }
  }
  const uintptr_t from = pad ? SDR_BANK_LO - 128 : a;
  const size_t want = SDR_BANK_HI + 64 - from;
  void *q = heap_caps_malloc(want, caps);
  if (pad) heap_caps_free(pad);
  const uintptr_t qa = (uintptr_t)q;
  const bool ok = q && qa + want >= SDR_BANK_HI + 8 && (pad ? qa <= SDR_BANK_LO : qa == a);
  if (!ok) { if (q) heap_caps_free(q); snprintf(sdrErr, sizeof(sdrErr), "bank %08lX", (unsigned long)qa); return false; }
  sdrBlock = q;                                            // never freed
  return true;
}

// ============================ SDR: radio front end =============================
extern "C" {
  void phy_set_chanfreq(unsigned mhz, unsigned mode);      // libphy.a: LO to any MHz; mode 0 = 20 MHz path, 1 = wide
  void phy_stop_tx_tone(unsigned);
  void phy_pbus_workmode(void);
  void phy_pbus_xpd_tx_off(void);
  void phy_pbus_xpd_rx_on(unsigned);
  void phy_set_rxclk_en(unsigned);
  uint32_t sdr_dump_window(uint32_t maxPolls);             // assembly below
}
// The only code that runs while the dump engine owns the SRAM bank. Interrupts are off (mstatus.MIE), and it
// uses registers t0-t6 / a0-a1 only: no stack, no globals, nothing that could live in the bank. The steps are
// the tail of adctrig(): owner -> source 15 -> enable -> trigger pulse -> wait for "done" -> disable -> owner back.
__asm__(
  ".pushsection .text.sdr_dump_window,\"ax\",@progbits\n"
  ".global sdr_dump_window\n"
  ".type sdr_dump_window,@function\n"
  ".balign 4\n"
  "sdr_dump_window:\n"
  "  csrrci t6, mstatus, 8\n"          // t6 = old mstatus, interrupts off
  "  li   t0, 0x60095004\n"            // SRAM owner
  "  li   t1, 0x600a9000\n"            // dump engine
  "  lw   t2, 0(t0)\n"                 // t2 = owner as found
  "  li   t3, 0xfffff0ff\n"
  "  and  t4, t2, t3\n"
  "  ori  t4, t4, 0x200\n"             // bank 1 -> engine
  "  sw   t4, 0(t0)\n"
  "  lw   t4, 0(t0)\n"
  "  li   t3, 0x10000\n"
  "  or   t4, t4, t3\n"                // upper half
  "  sw   t4, 0(t0)\n"
  "  lw   t4, 4(t1)\n"
  "  li   t3, 0xffcfffff\n"
  "  and  t4, t4, t3\n"
  "  sw   t4, 4(t1)\n"
  "  lw   t4, 4(t1)\n"
  "  li   t3, 0xfffdffff\n"
  "  and  t4, t4, t3\n"
  "  sw   t4, 4(t1)\n"
  "  li   t5, 0x600a20b4\n"
  "  lw   t4, 0(t5)\n"
  "  andi t4, t4, -2\n"
  "  sw   t4, 0(t5)\n"
  "  lw   t4, 8(t1)\n"
  "  li   t3, 0x1e0000\n"
  "  or   t4, t4, t3\n"                // source 15 = receiver I/Q
  "  sw   t4, 8(t1)\n"
  "  lw   t4, 4(t1)\n"
  "  li   t3, 0x80000000\n"
  "  or   t4, t4, t3\n"                // enable
  "  sw   t4, 4(t1)\n"
  "  lw   t4, 4(t1)\n"
  "  li   t3, 0x80000\n"
  "  or   t4, t4, t3\n"                // trigger = 1
  "  sw   t4, 4(t1)\n"
  "  lw   t4, 4(t1)\n"
  "  li   t3, 0xfff7ffff\n"
  "  and  t4, t4, t3\n"                // trigger = 0
  "  sw   t4, 4(t1)\n"
  "  li   t3, 0x40000\n"               // done flag
  "  li   a1, 0\n"
  "1:\n"
  "  lw   t4, 4(t1)\n"
  "  and  t4, t4, t3\n"
  "  bnez t4, 2f\n"
  "  addi a0, a0, -1\n"
  "  bnez a0, 1b\n"
  "  j    3f\n"
  "2:\n"
  "  li   a1, 1\n"
  "3:\n"
  "  lw   t4, 4(t1)\n"
  "  li   t3, 0x7fffffff\n"
  "  and  t4, t4, t3\n"                // disable
  "  sw   t4, 4(t1)\n"
  "  sw   t2, 0(t0)\n"                 // bank back to the CPU
  "  andi t6, t6, 8\n"
  "  csrs mstatus, t6\n"               // interrupts as they were
  "  mv   a0, a1\n"
  "  ret\n"
  ".size sdr_dump_window, .-sdr_dump_window\n"
  ".popsection\n"
);

static bool     sdrOn = false;
static int      gainManual = -1;                           // -1 = hardware AGC, else forced PHY gain index
static uint32_t capOk = 0, capTimeout = 0, capOverrun = 0;
static uint8_t  capGainLo = 0, capGainHi = 0;              // gain indices seen in the last capture
static inline uint32_t *sdrIq() { return (uint32_t *)SDR_BUF; }

static unsigned sdrGainMax() { const unsigned m = (REG_READ(REG_RX_GAIN) >> 8) & 127u; return m < 90u ? m : 0u; }
static void sdrGainWrite(unsigned manual, unsigned index) {  // force_rx_gain(manual, index, 0) of librftest.a
  REG_WRITE(REG_RX_GAIN, (REG_READ(REG_RX_GAIN) & 0x00ffffffu) | (index << 24));
  REG_WRITE(REG_RX_GAIN, REG_READ(REG_RX_GAIN) & ~(1u << 23));
  REG_WRITE(REG_RX_GAIN, (REG_READ(REG_RX_GAIN) & ~(1u << 23)) | ((manual & 1u) << 23));
}
static void sdrGainApply() {                               // ESP-SDR: gain_apply() for the C5
  const bool manual = gainManual >= 0;
  unsigned idx = manual ? (unsigned)gainManual : 40u;
  if (idx > sdrGainMax()) idx = sdrGainMax();
  if (manual) { sdrGainWrite(0, idx); esp_rom_delay_us(2); }
  sdrGainWrite(manual, idx);
  if (manual) {                                            // make the analog gain follow the index
    esp_rom_delay_us(2);
    const unsigned other = idx ? idx - 1u : 1u;
    const uint32_t held = (REG_READ(REG_RX_GAIN) & 0x00ffffffu) | (1u << 23);
    REG_WRITE(REG_RX_GAIN, held | (other << 24)); esp_rom_delay_us(2);
    REG_WRITE(REG_RX_GAIN, held | (idx << 24));   esp_rom_delay_us(2);
  }
}
static void sdrTune(unsigned mhz, unsigned mode) {         // ESP-SDR: prepare_rx() without the DC re-measurement
  phy_set_chanfreq(mhz, mode);
  phy_stop_tx_tone(1);
  phy_pbus_workmode();
  phy_pbus_xpd_tx_off();
  phy_pbus_xpd_rx_on(1);
  phy_set_rxclk_en(1);
  sdrGainApply();
}
// rate code: 0 = 80, 1 = 40, 2 = 20, 3 = 10, 4 = 8, 5 = 4 MS/s
static bool sdrCapture(uint32_t n, uint32_t rate) {
  if (!sdrOn || n < 16 || n > SDR_MAX_WORDS || rate > 5) return false;
  uint32_t *iq = sdrIq();
  for (uint32_t j = 0; j < n; j++) iq[j] = SDR_MARK;       // anything still holding the mark was not written
  for (uint32_t j = 0; j < 4; j++) iq[n + j] = SDR_SENT ^ j;
  // head of adctrig(n - 1, 0, 0, rate * 2, 0, ...)
  REG_WRITE(REG_DUMP_MODE, (REG_READ(REG_DUMP_MODE) & 0xff1fffffu) | ((rate << 21) & 0x00e00000u));
  REG_WRITE(0x600a9c04u, 0xffffffffu);
  REG_WRITE(0x600a0800u, REG_READ(0x600a0800u) | 4u);
  REG_WRITE(REG_DUMP_CTRL, (REG_READ(REG_DUMP_CTRL) & 0xfffe0000u) | (n & 0x1ffffu));
  REG_WRITE(REG_DUMP_CTRL, REG_READ(REG_DUMP_CTRL) & 0xfffdffffu);
  REG_WRITE(REG_DUMP_LANES, (REG_READ(REG_DUMP_LANES) & 0xff03ffffu) | 0x006c0000u);   // lane 3 = 27
  REG_WRITE(REG_DUMP_LANES, (REG_READ(REG_DUMP_LANES) & 0xfffc0fffu) | 0x0001a000u);   // lane 2 = 26
  REG_WRITE(REG_DUMP_LANES, (REG_READ(REG_DUMP_LANES) & 0xfffff03fu) | 0x00000640u);   // lane 1 = 25
  REG_WRITE(REG_DUMP_LANES, (REG_READ(REG_DUMP_LANES) & 0xffffffc0u) | 0x00000018u);   // lane 0 = 24
  REG_WRITE(REG_DUMP_LANES, REG_READ(REG_DUMP_LANES) | 0x01000000u);
  static const uint8_t msps[6] = {80, 40, 20, 10, 8, 4};
  const uint32_t expectUs = n / msps[rate] + 1;
  const bool done = sdr_dump_window((expectUs * 3 + 2000) * 40) != 0;   // ~25-40 polls per microsecond
  if (!done) { capTimeout++; return false; }
  uint8_t glo = 255, ghi = 0;
  for (uint32_t j = 0; j < n; j++) {
    const uint32_t w = iq[j];
    if (w == SDR_MARK) { capTimeout++; return false; }
    const uint8_t g = (uint8_t)(w >> 20);
    if (g < glo) glo = g;
    if (g > ghi) ghi = g;
  }
  for (uint32_t j = 0; j < 4; j++) if (iq[n + j] != (SDR_SENT ^ j)) { capOverrun++; return false; }
  capGainLo = glo; capGainHi = ghi; capOk++;
  return true;
}
static char wifiErr[41] = "";
static bool sdrRadioStart() {                              // ESP-SDR app_main(): Wi-Fi only powers and calibrates the PHY
  esp_err_t e = esp_event_loop_create_default();
  if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) { snprintf(wifiErr, sizeof(wifiErr), "event loop %s", esp_err_to_name(e)); return false; }
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  cfg.static_rx_buf_num = 4; cfg.dynamic_rx_buf_num = 16;  // little internal RAM is left above the bank
  cfg.tx_buf_type = 1; cfg.static_tx_buf_num = 0; cfg.dynamic_tx_buf_num = 16; cfg.cache_tx_buf_num = 4;
  cfg.ampdu_rx_enable = 0; cfg.ampdu_tx_enable = 0; cfg.csi_enable = 0;
  if ((e = esp_wifi_init(&cfg)) != ESP_OK)                    { snprintf(wifiErr, sizeof(wifiErr), "wifi init %s", esp_err_to_name(e)); return false; }
  esp_wifi_set_storage(WIFI_STORAGE_RAM);
  if ((e = esp_wifi_set_mode(WIFI_MODE_NULL)) != ESP_OK)      { snprintf(wifiErr, sizeof(wifiErr), "wifi mode %s", esp_err_to_name(e)); return false; }
  if ((e = esp_wifi_start()) != ESP_OK)                       { snprintf(wifiErr, sizeof(wifiErr), "wifi start %s", esp_err_to_name(e)); return false; }
  esp_wifi_set_ps(WIFI_PS_NONE);
  if ((e = esp_wifi_set_promiscuous(true)) != ESP_OK)         { snprintf(wifiErr, sizeof(wifiErr), "promisc %s", esp_err_to_name(e)); return false; }
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  modem_clock_module_enable(PERIPH_BT_MODULE);             // the capture touches 0x600a20b4 (BT block): keep its clock on
  return true;
}

// ---- DSP BEGIN (pure code: also compiled and tested on a PC) ----
static const int FFT_N = 512;
// Work arrays live in PSRAM (see dspAlloc): every static byte pushes the heap further into the capture bank.
static int16_t  *fftCos, *fftSin, *hannW;                  // [FFT_N/2], [FFT_N/2], [FFT_N]
static int32_t  *fRe, *fIm;                                // [FFT_N]
static uint64_t *binMax;                                   // [FFT_N]  strongest power of each FFT bin within one capture
static uint64_t *colPow;                                   // [LCD_W]  strongest power of each screen column within one sweep
static void fftInitTables() {
  for (int k = 0; k < FFT_N / 2; k++) {
    fftCos[k] = (int16_t)lrintf(32767.0f * cosf(2.0f * (float)M_PI * k / FFT_N));
    fftSin[k] = (int16_t)lrintf(32767.0f * sinf(2.0f * (float)M_PI * k / FFT_N));
  }
  for (int n = 0; n < FFT_N; n++) hannW[n] = (int16_t)lrintf(32767.0f * (0.5f - 0.5f * cosf(2.0f * (float)M_PI * n / (FFT_N - 1))));
}
static void fftRun() {                                     // complex radix-2 DIT, Q15 twiddles, /2 per stage (=> X/N)
  for (int i = 1, j = 0; i < FFT_N; i++) {
    int bit = FFT_N >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { int32_t t = fRe[i]; fRe[i] = fRe[j]; fRe[j] = t; t = fIm[i]; fIm[i] = fIm[j]; fIm[j] = t; }
  }
  for (int len = 2; len <= FFT_N; len <<= 1) {
    const int half = len >> 1, step = FFT_N / len;
    for (int i = 0; i < FFT_N; i += len)
      for (int k = 0; k < half; k++) {
        const int32_t wr = fftCos[k * step], wi = -fftSin[k * step];
        const int a = i + k, b = a + half;
        const int32_t tr = (int32_t)(((int64_t)fRe[b] * wr - (int64_t)fIm[b] * wi) >> 15);
        const int32_t ti = (int32_t)(((int64_t)fRe[b] * wi + (int64_t)fIm[b] * wr) >> 15);
        const int32_t ur = fRe[a], ui = fIm[a];
        fRe[a] = (ur + tr) >> 1; fIm[a] = (ui + ti) >> 1;
        fRe[b] = (ur - tr) >> 1; fIm[b] = (ui - ti) >> 1;
      }
  }
}
static inline int32_t sdrI(uint32_t w) { return ((int32_t)(w << 22)) >> 22; }    // bits 0-9, signed
static inline int32_t sdrQ(uint32_t w) { return -(((int32_t)(w << 12)) >> 22); } // bits 10-19 hold -Q
// One capture -> binMax[]: mean (DC) removed, Hann window, max-hold over the n / 512 consecutive FFTs.
static void sdrSpectrum(const uint32_t *iq, int n) {
  int64_t si = 0, sq = 0;
  for (int j = 0; j < n; j++) { si += sdrI(iq[j]); sq += sdrQ(iq[j]); }
  const int32_t mi = (int32_t)(si * 16 / n), mq = (int32_t)(sq * 16 / n);       // mean in 1/16 LSB
  for (int k = 0; k < FFT_N; k++) binMax[k] = 0;
  for (int f = 0; f + FFT_N <= n; f += FFT_N) {
    for (int k = 0; k < FFT_N; k++) {                      // sample in 1/8192 LSB, times the window
      const uint32_t w = iq[f + k];
      fRe[k] = (int32_t)(((int64_t)(sdrI(w) * 8192 - mi * 512) * hannW[k]) >> 15);
      fIm[k] = (int32_t)(((int64_t)(sdrQ(w) * 8192 - mq * 512) * hannW[k]) >> 15);
    }
    fftRun();
    for (int k = 0; k < FFT_N; k++) {
      const uint64_t p = (uint64_t)((int64_t)fRe[k] * fRe[k]) + (uint64_t)((int64_t)fIm[k] * fIm[k]);
      if (p > binMax[k]) binMax[k] = p;
    }
  }
  binMax[0] = (binMax[1] + binMax[FFT_N - 1]) / 2;         // what is left of the LO leakage
}
// binMax[] of a capture centred on cMHz -> colPow[] of a view f0..f1 MHz; only the middle useMHz are trusted.
static void sdrFold(int cMHz, int fsMHz, int useMHz, int f0, int f1) {
  const int64_t span = (int64_t)(f1 - f0) * FFT_N;         // everything in units of 1 MHz / FFT_N
  for (int k = 0; k < FFT_N; k++) {
    const int off = k < FFT_N / 2 ? k : k - FFT_N;         // bin offset from the centre, -N/2 .. N/2-1
    if (2 * abs(off) * fsMHz > useMHz * FFT_N) continue;
    const int64_t pos = (int64_t)(cMHz - f0) * FFT_N + (int64_t)off * fsMHz;
    if (pos < 0 || pos >= span) continue;
    const int x = (int)(pos * LCD_W / span);
    if (binMax[k] > colPow[x]) colPow[x] = binMax[k];
  }
}
static float sdrDbfs(uint64_t p) { return p ? 10.0f * log10f((float)p) - DBFS_OFFSET : -140.0f; }
// ---- DSP END ----

// ================================ Views / state ================================
static const View VIEWS[3] = {{"2.4G", 2400, 2496}, {"5.8G", 5650, 5938}, {"5G", 5150, 5918}};
static int      viewIdx = 0;                               // 0..2 = sweeps, 3 = ZOOM
static int      zoomFc = 2440, zoomSpan = 32;              // MHz
static int      curF0, curF1, curUse, curFs, curRate, curMode, curSteps, curWords, stepIdx = 0;
static bool     hold = false, sweepBad = false;
static float    *colDb, *pkHold, *sortBuf;                 // [LCD_W] each
static float    floorEma = -100.0f, yMin = -110.0f, sweepsPerS = 0;
static bool     floorValid = false;
static uint32_t sweepT0 = 0, sweepMs = 0;
static uint16_t *specImg = nullptr, *wfImg = nullptr, specPal[256];
static int      wfHead = 0;
static char     gainLab[12] = "AGC";

static const int SP_Y = 56, SP_H = 120, AX_Y = 178, WF_Y = 194, WF_H = 192, ST_Y = 390;
static const Button bView[4] = {{2, 408, 77, 32, "2.4G"}, {81, 408, 77, 32, "5.8G"}, {160, 408, 77, 32, "5G"}, {239, 408, 79, 32, "ZOOM"}};
static const Button bLeft = {2, 444, 77, 32, "<"}, bRight = {81, 444, 77, 32, ">"}, bHold = {239, 444, 79, 32, "HOLD"};
static Button bGain() { Button b = {160, 444, 77, 32, gainLab}; return b; }

static void *bigAlloc(size_t bytes) {                      // PSRAM first, zeroed
  void *p = heap_caps_calloc(1, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p ? p : calloc(1, bytes);
}
static bool dspAlloc() {
  fftCos = (int16_t *)bigAlloc(sizeof(int16_t) * FFT_N / 2); fftSin = (int16_t *)bigAlloc(sizeof(int16_t) * FFT_N / 2);
  hannW  = (int16_t *)bigAlloc(sizeof(int16_t) * FFT_N);
  fRe = (int32_t *)bigAlloc(sizeof(int32_t) * FFT_N); fIm = (int32_t *)bigAlloc(sizeof(int32_t) * FFT_N);
  binMax = (uint64_t *)bigAlloc(sizeof(uint64_t) * FFT_N); colPow = (uint64_t *)bigAlloc(sizeof(uint64_t) * LCD_W);
  colDb = (float *)bigAlloc(sizeof(float) * LCD_W); pkHold = (float *)bigAlloc(sizeof(float) * LCD_W); sortBuf = (float *)bigAlloc(sizeof(float) * LCD_W);
  specImg = (uint16_t *)bigAlloc((size_t)LCD_W * SP_H * 2);
  wfImg   = (uint16_t *)bigAlloc((size_t)LCD_W * WF_H * 2);
  return fftCos && fftSin && hannW && fRe && fIm && binMax && colPow && colDb && pkHold && sortBuf && specImg && wfImg;
}
static void palInit() {                                    // black - blue - cyan - green - yellow - red - white
  static const float st[8] = {0.0f, 0.15f, 0.35f, 0.5f, 0.65f, 0.8f, 0.92f, 1.0f};
  static const uint8_t cc[8][3] = {{0, 0, 0}, {0, 0, 96}, {0, 0, 255}, {0, 255, 255}, {0, 255, 0}, {255, 255, 0}, {255, 0, 0}, {255, 255, 255}};
  for (int i = 0; i < 256; i++) {
    const float f = i / 255.0f; int k = 0; while (k < 6 && f > st[k + 1]) k++;
    const float t = (f - st[k]) / (st[k + 1] - st[k]);
    const uint8_t r = (uint8_t)(cc[k][0] + t * (cc[k + 1][0] - cc[k][0])), g = (uint8_t)(cc[k][1] + t * (cc[k + 1][1] - cc[k][1])), b = (uint8_t)(cc[k][2] + t * (cc[k + 1][2] - cc[k][2]));
    specPal[i] = be16((uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)));
  }
}
static void imgText(uint16_t *img, int W, int H, int x, int y, const char *s, uint16_t colBe) {
  for (; *s; s++, x += FONT_W) {
    const uint8_t ch = (uint8_t)*s; if (ch < FONT_FIRST || ch > FONT_LAST) continue;
    const uint8_t *g = font8x13[ch - FONT_FIRST];
    for (int r = 0; r < FONT_H; r++) for (int c = 0; c < FONT_W; c++)
      if (g[r] & (0x80 >> c)) { const int px = x + c, py = y + r; if (px >= 0 && px < W && py >= 0 && py < H) img[py * W + px] = colBe; }
  }
}
static void drawHeader() {
  lcdFill(0, 0, LCD_W, 36, C_BG);
  int x = drawText(8, 5, "E", C_BRAND_E, C_BG, 2);
  x = drawText(x, 5, "lectgpl", C_WHITE, C_BG, 2);
  drawText(x + 12, 5, "SDR", C_ACCENT, C_BG, 2);
  lcdFill(0, 34, LCD_W, 2, C_ACCENT);
}
static void drawBattery() {
  if (!axpOk) return;
  const int s1 = i2cR8(A_AXP, 0x00), pct = i2cR8(A_AXP, 0xA4);
  if (s1 < 0) return;
  if (s1 & 0x08) drawTextf(264, 12, (s1 & 0x20) ? C_GREEN : C_WHITE, C_BG, 1, "%4d%%", constrain(pct, 0, 100));
  else drawText(264, 12, "  USB", C_GREEN);
}
static void drawButtons() {
  for (int i = 0; i < 4; i++) drawButton(bView[i], i == viewIdx, C_ACCENT);
  drawButton(bLeft, false, C_CYAN); drawButton(bRight, false, C_CYAN);
  if (gainManual < 0) snprintf(gainLab, sizeof(gainLab), "AGC"); else snprintf(gainLab, sizeof(gainLab), "G%d", gainManual);
  drawButton(bGain(), gainManual >= 0, C_YELLOW);
  drawButton(bHold, hold, C_RED);
}
static void drawInfo() {                                   // view, sample rate, RX gain indices seen, failed captures
  drawTextf(0, 40, C_CYAN, C_BG, 1, "%4d-%4d MHz  %2d MS/s  g%2u-%-2u err%-5lu", curF0, curF1, curFs, capGainLo, capGainHi, (unsigned long)(capTimeout + capOverrun));
}
static void drawAxis() {
  lcdFill(0, AX_Y, LCD_W, 14, C_BG);
  for (int i = 0; i <= 4; i++) {
    char t[12]; snprintf(t, sizeof(t), "%d", curF0 + (curF1 - curF0) * i / 4);
    const int w = (int)strlen(t) * FONT_W, x = constrain(i * (LCD_W - 1) / 4 - w / 2, 0, LCD_W - w);
    drawText(x, AX_Y, t, C_GRAY);
  }
  drawInfo();
}
// Select what is measured. The picture restarts because the frequency axis changed.
static void applyView() {
  if (viewIdx < 3) { curF0 = VIEWS[viewIdx].f0; curF1 = VIEWS[viewIdx].f1; curUse = 32; curRate = 1; curWords = SWEEP_WORDS; }
  else {
    const bool hi = zoomFc > 3000;
    zoomFc = constrain(zoomFc, hi ? 4816 : 2216, hi ? 5984 : 2684);
    curUse = zoomSpan; curRate = zoomSpan == 32 ? 1 : 2; curWords = ZOOM_WORDS;
    curF0 = zoomFc - zoomSpan / 2; curF1 = zoomFc + zoomSpan / 2;
  }
  curFs = curRate == 1 ? 40 : 20; curMode = curRate == 1 ? 1 : 0;
  curSteps = (curF1 - curF0) / curUse;
  stepIdx = 0; sweepBad = false; sweepsPerS = 0;
  for (int x = 0; x < LCD_W; x++) { colPow[x] = 0; pkHold[x] = -200.0f; }
  if (wfImg) memset(wfImg, 0, (size_t)LCD_W * WF_H * 2);
  lcdFill(0, WF_Y, LCD_W, WF_H, C_BLACK);
  drawAxis(); drawButtons();
}
static void renderSweep() {
  int n = 0;
  for (int x = 0; x < LCD_W; x++) { colDb[x] = colPow[x] ? sdrDbfs(colPow[x]) : NAN; if (colPow[x]) sortBuf[n++] = colDb[x]; }
  if (!n) return;
  for (int x = 0; x < LCD_W; x++) if (isnan(colDb[x])) {   // a column without an FFT bin: copy a neighbour
    int l = x - 1, r = x + 1;
    while (l >= 0 && isnan(colDb[l])) l--;
    while (r < LCD_W && !colPow[r]) r++;
    colDb[x] = l >= 0 ? colDb[l] : r < LCD_W ? sdrDbfs(colPow[r]) : -140.0f;
  }
  std::nth_element(sortBuf, sortBuf + n * 15 / 100, sortBuf + n);       // noise floor = 15th percentile
  const float fl = sortBuf[n * 15 / 100];
  if (!floorValid) floorEma = fl;                          // first sweep after boot or after a gain change
  else if (viewIdx < 3 || fl < floorEma) floorEma += 0.2f * (fl - floorEma);   // ZOOM may sit inside one wide signal:
  floorValid = true;                                       //   there the floor is only allowed to go down
  const float decay = constrain(sweepMs * 0.010f, 0.05f, 6.0f);         // peak-hold trace falls 10 dB per second
  if (fabsf(yMin - (floorEma - 10.0f)) > 6.0f) yMin = 10.0f * roundf((floorEma - 10.0f) / 10.0f);   // bottom of the plot, on a 10 dB grid
  int pk = 0;
  const uint16_t grid = be16(C_DGRAY), white = be16(C_WHITE), gray = be16(C_GRAY);
  for (int x = 0; x < LCD_W; x++) {
    if (colDb[x] > colDb[pk]) pk = x;
    pkHold[x] = max(pkHold[x] - decay, colDb[x]);
    const int h  = constrain((int)((colDb[x] - yMin) / DB_RANGE * SP_H), 0, SP_H);
    const int hp = constrain((int)((pkHold[x] - yMin) / DB_RANGE * SP_H), 0, SP_H - 1);
    const bool vline = (x % 80) == 0;
    for (int y = 0; y < SP_H; y++) {
      const int fromBottom = SP_H - 1 - y;
      uint16_t c = fromBottom < h ? specPal[constrain(fromBottom * 255 / SP_H + 40, 0, 255)] : (vline || (y % 20) == 0) ? grid : 0;
      if (fromBottom == hp) c = white;
      specImg[y * LCD_W + x] = c;
    }
  }
  for (int i = 0; i < 6; i++) {                            // dBFS scale, on black so it stays readable over the trace
    char t[12]; snprintf(t, sizeof(t), "%d", (int)(yMin + DB_RANGE) - i * 10);
    const int tw = (int)strlen(t) * FONT_W + 2;
    for (int y = i * 20 + 2; y < i * 20 + 2 + FONT_H; y++) for (int x = 0; x < tw; x++) specImg[y * LCD_W + x] = 0;
    imgText(specImg, LCD_W, SP_H, 1, i * 20 + 2, t, gray);
  }
  lcdBlit(0, SP_Y, LCD_W, SP_H, (const uint8_t *)specImg);
  wfHead = (wfHead + WF_H - 1) % WF_H;                     // newest row on top
  uint16_t *row = wfImg + wfHead * LCD_W;
  for (int x = 0; x < LCD_W; x++) row[x] = specPal[constrain((int)((colDb[x] - yMin) / DB_RANGE * 255.0f), 0, 255)];
  SPI.beginTransaction(lcdSpi); digitalWrite(PIN_LCD_CS, LOW);
  lcdWindowRaw(0, WF_Y, LCD_W - 1, WF_Y + WF_H - 1);
  for (int r = 0; r < WF_H; r++) SPI.writeBytes((const uint8_t *)(wfImg + ((wfHead + r) % WF_H) * LCD_W), LCD_W * 2);
  digitalWrite(PIN_LCD_CS, HIGH); SPI.endTransaction();
  const float pkMHz = curF0 + (pk + 0.5f) * (curF1 - curF0) / LCD_W;
  drawTextf(0, ST_Y, sweepBad ? C_RED : C_WHITE, C_BG, 1, "Pk %7.2f MHz %4.0f dBFS %+3.0f dB %4.1f/s ", pkMHz, colDb[pk], colDb[pk] - floorEma, sweepsPerS);
}
// One capture per call, so that touch stays responsive during a 24-step sweep.
static void sdrStep() {
  if (stepIdx == 0) { sweepT0 = millis(); sweepBad = false; for (int x = 0; x < LCD_W; x++) colPow[x] = 0; }
  const int c = curF0 + curUse / 2 + stepIdx * curUse;
  _lock_t lock = phy_get_lock();                           // same lock esp_phy_enable()/disable() take
  if (lock) _lock_acquire(&lock);
  sdrTune((unsigned)c, (unsigned)curMode);
  esp_rom_delay_us(300);
  const bool ok = sdrCapture((uint32_t)curWords, (uint32_t)curRate);
  if (lock) _lock_release(&lock);
  if (ok) { sdrSpectrum(sdrIq(), curWords); sdrFold(c, curFs, curUse, curF0, curF1); } else sweepBad = true;
  if (++stepIdx < curSteps) return;
  stepIdx = 0;
  sweepMs = millis() - sweepT0;
  const float s = sweepMs ? 1000.0f / sweepMs : 0;
  sweepsPerS = sweepsPerS > 0 ? sweepsPerS + 0.3f * (s - sweepsPerS) : s;
  renderSweep();
}
static void statusLine() {                                 // once per second: info row + a line on the console
  static uint32_t lastOk = 0;
  drawInfo();
  Serial.printf("SDR %d-%d MHz: %lu captures/s, timeouts %lu, overruns %lu, gain idx %u..%u (max %u), sweep %lu ms, floor %.1f dBFS, heap int %lu\n",
                curF0, curF1, (unsigned long)(capOk - lastOk), (unsigned long)capTimeout, (unsigned long)capOverrun, capGainLo, capGainHi, sdrGainMax(),
                (unsigned long)sweepMs, floorEma, (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  lastOk = capOk;
}
static void setView(int v) { viewIdx = (v + 4) % 4; applyView(); }
static void onTouch(uint16_t x, uint16_t y) {
  for (int i = 0; i < 4; i++) if (hit(bView[i], x, y)) {
    if (i == 3 && viewIdx == 3) zoomSpan = zoomSpan == 32 ? 16 : 32;   // ZOOM again: other span
    setView(i); return;
  }
  if (hit(bLeft, x, y) || hit(bRight, x, y)) {
    const int d = hit(bRight, x, y) ? 1 : -1;
    if (viewIdx == 3) { zoomFc += d * zoomSpan / 4; applyView(); } else setView(viewIdx + d);
    return;
  }
  if (hit(bGain(), x, y)) {                                // AGC -> max -> max-8 -> ... -> AGC
    const int mx = (int)sdrGainMax();
    if (gainManual < 0) gainManual = mx; else gainManual = gainManual >= 16 ? gainManual - 8 : -1;
    floorValid = false; drawButtons(); return;
  }
  if (hit(bHold, x, y)) { hold = !hold; drawButtons(); return; }
  if (y >= SP_Y && y < WF_Y + WF_H) {                      // tap the picture: ZOOM there
    zoomFc = curF0 + (int)lroundf((x + 0.5f) * (curF1 - curF0) / LCD_W);
    setView(3);
  }
}
static void fatal(const char *l1, const char *l2) {
  lcdFill(0, 37, LCD_W, LCD_H - 37, C_BG);
  drawText(8, 60, l1, C_RED, C_BG, 2);
  drawText(8, 96, l2, C_YELLOW);
  drawText(8, 120, "See the Serial Monitor (115200)", C_GRAY);
  Serial.printf("FATAL: %s | %s\n", l1, l2);
}

// ================================ setup / loop ================================
void setup() {
  const bool bankOk = sdrReserveBank();                    // FIRST: before any other allocation
  const size_t intFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);
  Serial.println("\n=== Electgpl ESP32-C5 SDR spectrum v0.1 ===");
  Serial.printf("SRAM bank: %s  block %p  internal heap left %lu B  PSRAM %lu B\n", bankOk ? "reserved" : sdrErr, sdrBlock,
                (unsigned long)intFree, (unsigned long)ESP.getPsramSize());
  pinMode(PIN_SD_CS, OUTPUT); digitalWrite(PIN_SD_CS, HIGH);
  pinMode(PIN_LCD_CS, OUTPUT); digitalWrite(PIN_LCD_CS, HIGH);
  pinMode(PIN_LCD_DC, OUTPUT); digitalWrite(PIN_LCD_DC, HIGH);
  pinMode(PIN_TP_INT, INPUT_PULLUP); pinMode(PIN_BOOT, INPUT_PULLUP);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
  axpOk = axpInit();
  exioOk = exioInit();
  touchOk = i2cPresent(A_FT6336);
  SPI.begin(PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);
  lcdInit();
  lcdFill(0, 0, LCD_W, LCD_H, C_BG);
  drawHeader(); drawBattery();
  if (exioOk) backlightSet(BACKLIGHT_PCT);
  drawText(8, 60, "Starting the radio...", C_GRAY);

  if (!psramFound() || !dspAlloc()) { fatal("PSRAM needed", "Tools > PSRAM > Enabled"); return; }
  if (!bankOk) { fatal("SDR RAM bank busy", sdrErr); return; }
  if (!sdrRadioStart()) { fatal("Radio start failed", wifiErr); return; }
  fftInitTables(); palInit();
  sdrOn = true;
  Serial.printf("Radio up. Gain index max %u. Internal heap %lu B, largest %lu B\n", sdrGainMax(),
                (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  lcdFill(0, 37, LCD_W, LCD_H - 37, C_BG);
  applyView();

  _lock_t lock = phy_get_lock();                           // one test capture, with the first words on the console
  if (lock) _lock_acquire(&lock);
  sdrTune(2440, 1); esp_rom_delay_us(300);
  const uint32_t us0 = micros();
  const bool ok = sdrCapture(1024, 1);
  const uint32_t us = micros() - us0;
  if (lock) _lock_release(&lock);
  Serial.printf("Test capture 1024 @ 40 MS/s: %s in %lu us, gain idx %u..%u\n", ok ? "OK" : "FAILED", (unsigned long)us, capGainLo, capGainHi);
  for (int j = 0; j < 8; j++) Serial.printf("  %08lX  I %+4ld  Q %+4ld\n", (unsigned long)sdrIq()[j], (long)sdrI(sdrIq()[j]), (long)sdrQ(sdrIq()[j]));
}

void loop() {
  static uint32_t tSec = 0, bootDown = 0;
  static bool touchPrev = false, bootPrev = false;
  const uint32_t now = millis();
  if (sdrOn && !hold) sdrStep();
  if (now - tSec >= 1000) { tSec = now; drawBattery(); if (sdrOn) statusLine(); }

  uint16_t x = 0, y = 0;
  const bool touching = touchOk && touchRead(x, y);
  if (touching && !touchPrev && sdrOn) onTouch(x, y);
  touchPrev = touching;

  const bool bootNow = digitalRead(PIN_BOOT) == LOW;       // BOOT: next view
  if (bootNow && !bootPrev) bootDown = now;
  if (!bootNow && bootPrev && now - bootDown > 30 && sdrOn) setView(viewIdx + 1);
  bootPrev = bootNow;
  delay(hold || !sdrOn ? 10 : 1);
}

/*
 * STM32F411 "Black Pill" oscilloscope  (Arduino / STM32duino core)
 * ------------------------------------------------------------------
 * Port of the ESP32 I2S-ADC scope feature set, redesigned for the F411:
 *
 *   - ADC1 is triggered by TIM2 TRGO and filled by DMA2/Stream0 (no CPU in
 *     the sampling loop, exact sample rate, no jitter, no __disable_irq()).
 *   - Capture is double-buffered: the next capture runs in the background
 *     while the current frame is being drawn.
 *   - Display is drawn in 30-row strips and pushed with DMA2/Stream3 over
 *     SPI1 in 16-bit mode (one pass, no per-pixel erase, no flicker).
 *   - Software trigger with hysteresis, sub-sample interpolation, pre-trigger.
 *   - VDDA is measured from the internal VREFINT, so voltages are accurate
 *     even if the 3.3 V rail is not exactly 3.3 V.
 *
 * Wiring (unchanged):
 *   TFT: SCK=PA5  MOSI=PA7  DC=PB0  CS=PB1  RST->3.3V  VCC/LED->5V
 *   Probe input: PA3 (97.1k series / 9.8k shunt divider -> 10.91:1)
 *   Buttons (to GND): OK=PA1  PLUS=PA2  MINUS=PA6  BACK=PA4
 *
 * Needs: Adafruit_GFX (only used for text via GFXcanvas16).
 */
#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <math.h>


struct Analysis { float minC, maxC, meanC, freq; bool digital; };
struct Frame {
  bool valid = false;
  uint16_t* buf = nullptr;
  uint32_t n = 0;
  float rate = 0;
  bool hasTrig = false;
  float trig = 0;
  Analysis a = {0, 0, 0, 0, false};
};

// ============================================================================
// USER CONFIG
// ============================================================================
#define R_SERIES_OHM    97100.0f          // measured top resistor
#define R_SHUNT_OHM      9800.0f          // measured bottom resistor
#define PROBE_DIV       ((R_SERIES_OHM + R_SHUNT_OHM) / R_SHUNT_OHM)   // 10.908

#define BUTTON_Ok       PA1
#define BUTTON_Plus     PA2
#define BUTTON_Minus    PA6
#define BUTTON_Back     PA4
#define DEBOUNCE_MS     160

#define LCD_SPI_BR      1      // 0 = /2 (50 MHz), 1 = /4 (25 MHz, safe), 2 = /8
#define INVERT_COLORS   false

// ADC sample time code: 0=3, 1=15, 2=28, 3=56 cycles ... (see SMP_CYCLES)
// 28 cycles is right for the ~9 kOhm divider. With an op-amp buffer in front
// of PA3 use 0 or 1 for up to ~1.4 Msps (then raise RATE_CAP below).
#define ADC_SMP_CODE    2
#define RATE_CAP        500000.0f

// ============================================================================
// GEOMETRY / COLORS
// ============================================================================
#define SCREEN_W   320
#define SCREEN_H   240
#define GRID_X     30
#define GRID_Y     30
#define GRID_W     280
#define GRID_H     180
#define DIV_X      35          // px per horizontal division (8 divisions)
#define DIV_Y      30          // px per vertical division   (6 divisions)
#define STRIP_H    30
#define STRIP_PX   (GRID_W * STRIP_H)
#define BAR_H      24
#define FOOT_H     22
#define PRE_PX     35          // trigger point sits 1 div from the left edge

#define C_BLACK    0x0000
#define C_WHITE    0xFFFF
#define C_GRID     0x39E7
#define C_AXIS     0x6B4D
#define C_BLUE     0x001F
#define C_NAVY     0x000F
#define C_YELLOW   0xFFE0
#define C_CYAN     0x07FF
#define C_GREEN    0x07E0
#define C_ORANGE   0xFD20

#define ACQ_MAX    2048

// ============================================================================
// RAW REGISTER BITS (own names so we don't depend on CMSIS macro spelling)
// ============================================================================
#define K_SPI_SPE     (1u << 6)
#define K_SPI_DFF     (1u << 11)
#define K_SPI_TXE     (1u << 1)
#define K_SPI_BSY     (1u << 7)
#define K_SPI_TXDMAEN (1u << 1)

#define DC_LOW()   (GPIOB->BSRR = (1u << (0 + 16)))
#define DC_HIGH()  (GPIOB->BSRR = (1u << 0))
#define CS_LOW()   (GPIOB->BSRR = (1u << (1 + 16)))
#define CS_HIGH()  (GPIOB->BSRR = (1u << 1))

// ============================================================================
// SHARED STATE
// ============================================================================
static const float    V_DIV[]    = {0.1f, 0.2f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f};     // V/div (true volts)
static const uint32_t T_DIV_US[] = {20, 50, 100, 200, 500, 1000, 2000, 5000,
                                    10000, 20000, 50000, 100000};                  // us/div
#define N_VDIV  (sizeof(V_DIV) / sizeof(V_DIV[0]))
#define N_TDIV  (sizeof(T_DIV_US) / sizeof(T_DIV_US[0]))
static const uint16_t SMP_CYCLES[8] = {3, 15, 28, 56, 84, 112, 144, 480};

enum Option {
  None, Autoscale, Vdiv, Sdiv, Offset, TOffset, Filter, Stop, Mode,
  Single, Clear, Reset, Probe, UpdateF, Cursor1, Cursor2, OPTION_COUNT
};
static const char* const OPT_NAME[OPTION_COUNT] = {
  "", "AUTOSCALE", "V/DIV", "S/DIV", "OFFSET", "T-OFFSET", "FILTER", "RUN/STOP",
  "MODE", "SINGLE", "CLEAR", "RESET", "PROBE", "UPDATE", "CURSOR 1", "CURSOR 2"};
static const char* const FILTER_NAME[] = {"Off", "MA4", "MA16", "Med3"};
static const char* const MODE_NAME[]   = {"Auto", "Analog", "Digital"};
static const char* const UPD_NAME[]    = {"Fast", "100ms", "300ms"};
static const uint16_t    UPD_MS[]      = {0, 100, 300};

static Option  opt = Stop;
static bool    stop = false, single_armed = false;
static bool    ui_dirty = true, menu_action = true, hdr_dirty = true, new_frame = false;
static bool    do_autoscale = false, restart_cap = true, full_clear = true;
static int8_t  vi = 3, ti = 5;                 // indexes into V_DIV / T_DIV_US
static float   vc = 2.5f;                      // true volts at screen centre
static int16_t toffset_px = 0;                 // + = trace moves right
static uint8_t filt = 0, mode = 0, upd = 0;    // see *_NAME
static float   probe = PROBE_DIV;
static bool    curs_on = false;
static int16_t cx[2] = {70, 210};

static float   vdda = 3.3f;                    // measured analog supply
static float   k_volt = 0;                     // true volts per ADC count

static GFXcanvas16* bar;                       // text canvas (header / footer)

// ============================================================================
// LOW-LEVEL LCD (SPI1 registers + DMA2 Stream3)
// ============================================================================
static uint16_t strip[2][STRIP_PX] __attribute__((aligned(4)));
static bool     lcd_dma_busy = false;

static inline void spi_wait_idle() {
  while (!(SPI1->SR & K_SPI_TXE)) {}
  while (SPI1->SR & K_SPI_BSY) {}
}
static inline void spi_wr8(uint8_t v) {
  while (!(SPI1->SR & K_SPI_TXE)) {}
  SPI1->DR = v;
}
static void lcd_cmd(uint8_t c) {
  spi_wait_idle(); DC_LOW(); CS_LOW(); spi_wr8(c); spi_wait_idle(); CS_HIGH();
}
static void lcd_dat(uint8_t d) {
  spi_wait_idle(); DC_HIGH(); CS_LOW(); spi_wr8(d); spi_wait_idle(); CS_HIGH();
}
static void lcd_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  lcd_cmd(0x2A);
  DC_HIGH(); CS_LOW();
  spi_wr8(x0 >> 8); spi_wr8(x0 & 0xFF); spi_wr8(x1 >> 8); spi_wr8(x1 & 0xFF);
  spi_wait_idle(); CS_HIGH();
  lcd_cmd(0x2B);
  DC_HIGH(); CS_LOW();
  spi_wr8(y0 >> 8); spi_wr8(y0 & 0xFF); spi_wr8(y1 >> 8); spi_wr8(y1 & 0xFF);
  spi_wait_idle(); CS_HIGH();
  lcd_cmd(0x2C);
}
static void lcd_stream_begin() {                 // after lcd_window(): 16-bit pixel mode
  spi_wait_idle();
  DC_HIGH(); CS_LOW();
  SPI1->CR1 &= ~K_SPI_SPE;
  SPI1->CR1 |= K_SPI_DFF;
  SPI1->CR1 |= K_SPI_SPE;
  SPI1->CR2 |= K_SPI_TXDMAEN;
}
static void lcd_dma_wait() {
  if (lcd_dma_busy) {
    while (!(DMA2->LISR & (1u << 27))) {}        // TCIF3
    lcd_dma_busy = false;
  }
}
static void lcd_dma_start(const uint16_t* p, uint32_t n) {
  DMA2_Stream3->CR &= ~1u;
  while (DMA2_Stream3->CR & 1u) {}
  DMA2->LIFCR  = (0x3Du << 22);                  // clear all stream-3 flags
  DMA2_Stream3->PAR  = (uint32_t)&SPI1->DR;
  DMA2_Stream3->M0AR = (uint32_t)p;
  DMA2_Stream3->NDTR = n;
  // CH3, prio medium, MSIZE=PSIZE=16 bit, MINC, mem->periph, EN
  DMA2_Stream3->CR = (3u << 25) | (1u << 16) | (1u << 13) | (1u << 11) | (1u << 10) | (1u << 6) | 1u;
  lcd_dma_busy = true;
}
static void lcd_stream_end() {
  lcd_dma_wait();
  spi_wait_idle();
  CS_HIGH();
  SPI1->CR2 &= ~K_SPI_TXDMAEN;
  SPI1->CR1 &= ~K_SPI_SPE;
  SPI1->CR1 &= ~K_SPI_DFF;
  SPI1->CR1 |= K_SPI_SPE;
}
static void lcd_push(int x, int y, int w, int h, const uint16_t* p) {
  lcd_window(x, y, x + w - 1, y + h - 1);
  lcd_stream_begin();
  lcd_dma_start(p, (uint32_t)w * h);
  lcd_stream_end();
}
static void lcd_fill(int x, int y, int w, int h, uint16_t color) {
  for (int i = 0; i < STRIP_PX; i++) strip[0][i] = color;
  lcd_window(x, y, x + w - 1, y + h - 1);
  lcd_stream_begin();
  uint32_t total = (uint32_t)w * h;
  while (total) {
    uint32_t chunk = total > STRIP_PX ? STRIP_PX : total;
    lcd_dma_wait();
    lcd_dma_start(strip[0], chunk);
    total -= chunk;
  }
  lcd_stream_end();
}

static void lcd_hw_init() {
  RCC->AHB1ENR |= (1u << 0) | (1u << 1) | (1u << 22);      // GPIOA, GPIOB, DMA2
  RCC->APB2ENR |= (1u << 12);                              // SPI1
  pinMode(PB0, OUTPUT);
  pinMode(PB1, OUTPUT);
  CS_HIGH(); DC_HIGH();
  GPIOA->MODER   = (GPIOA->MODER & ~((3u << 10) | (3u << 14))) | (2u << 10) | (2u << 14);
  GPIOA->OSPEEDR |= (3u << 10) | (3u << 14);
  GPIOA->AFR[0]  = (GPIOA->AFR[0] & ~((0xFu << 20) | (0xFu << 28))) | (5u << 20) | (5u << 28);
  SPI1->CR1 = 0;
  SPI1->CR2 = 0;
  SPI1->CR1 = (1u << 2) | (1u << 8) | (1u << 9) | ((uint32_t)LCD_SPI_BR << 3);   // MSTR | SSI | SSM | BR
  SPI1->CR1 |= K_SPI_SPE;
}

static void lcd_init() {
  lcd_cmd(0x01); delay(100);
  lcd_cmd(0x28);
  lcd_cmd(0xCF); lcd_dat(0x00); lcd_dat(0xD9); lcd_dat(0x30);
  lcd_cmd(0xED); lcd_dat(0x64); lcd_dat(0x03); lcd_dat(0x12); lcd_dat(0x81);
  lcd_cmd(0xE8); lcd_dat(0x85); lcd_dat(0x10); lcd_dat(0x78);
  lcd_cmd(0xCB); lcd_dat(0x39); lcd_dat(0x2C); lcd_dat(0x00); lcd_dat(0x34); lcd_dat(0x02);
  lcd_cmd(0xF7); lcd_dat(0x20);
  lcd_cmd(0xEA); lcd_dat(0x00); lcd_dat(0x00);
  lcd_cmd(0xC0); lcd_dat(0x21);
  lcd_cmd(0xC1); lcd_dat(0x12);
  lcd_cmd(0xC5); lcd_dat(0x32); lcd_dat(0x3C);
  lcd_cmd(0xC7); lcd_dat(0x94);
  lcd_cmd(0x36); lcd_dat(0xA0);                 // landscape, same as your rotation 3
  lcd_cmd(0x3A); lcd_dat(0x55);
  lcd_cmd(0xB1); lcd_dat(0x00); lcd_dat(0x18);
  lcd_cmd(0xB6); lcd_dat(0x08); lcd_dat(0x82); lcd_dat(0x27);
  lcd_cmd(0xE0);
  static const uint8_t gp[15] = {0x0F,0x2F,0x2B,0x0C,0x0E,0x08,0x54,0xA9,0x43,0x0A,0x0F,0x00,0x00,0x00,0x00};
  static const uint8_t gn[15] = {0x00,0x10,0x14,0x03,0x11,0x07,0x2B,0x56,0x3C,0x05,0x10,0x0F,0x3F,0x3F,0x0F};
  for (int i = 0; i < 15; i++) lcd_dat(gp[i]);
  lcd_cmd(0xE1);
  for (int i = 0; i < 15; i++) lcd_dat(gn[i]);
  lcd_cmd(INVERT_COLORS ? 0x21 : 0x20);
  lcd_cmd(0x11); delay(120);
  lcd_cmd(0x29); delay(50);
}

// ============================================================================
// ACQUISITION: TIM2 TRGO -> ADC1 (PA3) -> DMA2 Stream0
// ============================================================================
static uint16_t acqBuf[2][ACQ_MAX] __attribute__((aligned(4)));
static uint8_t  capIdx = 0;
static bool     capRunning = false;
static float    capRate = 0;
static uint32_t capN = 0;
static float    timClk = 0, adcClk = 0, rateMax = 0;
static uint32_t arrMin = 1;

static uint32_t ppre_shift(uint32_t code) {      // RCC PPREx field -> right shift
  static const uint8_t t[8] = {0, 0, 0, 0, 1, 2, 3, 4};
  return t[code & 7];
}

static float read_vdda() {
  ADC->CCR |= (1u << 23);                        // TSVREFE
  ADC1->SMPR1 = (7u << 21);                      // ch17: 480 cycles
  ADC1->SQR3  = 17;
  delay(2);
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) {
    ADC1->CR2 |= (1u << 30);                     // SWSTART
    while (!(ADC1->SR & (1u << 1))) {}           // EOC
    acc += ADC1->DR;
  }
  ADC1->SQR3  = 3;
  ADC1->SMPR1 = 0;
  ADC->CCR &= ~(1u << 23);
  float raw = acc / 16.0f;
  uint16_t cal = *(volatile uint16_t*)0x1FFF7A2A;       // VREFINT_CAL @ 3.3 V
  if (cal > 1000 && cal < 2200 && raw > 100.0f) return 3.3f * (float)cal / raw;
  return 3.3f;
}

static void adc_init() {
  RCC->AHB1ENR |= (1u << 0) | (1u << 22);        // GPIOA, DMA2
  RCC->APB1ENR |= (1u << 0);                     // TIM2
  RCC->APB2ENR |= (1u << 8);                     // ADC1
  GPIOA->MODER |= (3u << 6);                     // PA3 analog

  uint32_t hclk  = SystemCoreClock;
  uint32_t s1    = ppre_shift(RCC->CFGR >> 10);
  uint32_t s2    = ppre_shift(RCC->CFGR >> 13);
  float pclk1 = (float)(hclk >> s1), pclk2 = (float)(hclk >> s2);
  timClk = (s1 == 0) ? pclk1 : pclk1 * 2.0f;

  uint32_t code = 0;
  for (; code < 3; code++) if (pclk2 / (float)((code + 1) * 2) <= 30000000.0f) break;
  adcClk = pclk2 / (float)((code + 1) * 2);
  ADC->CCR = (ADC->CCR & ~(3u << 16)) | (code << 16);

  ADC1->CR1   = 0;                               // 12-bit, no scan
  ADC1->CR2   = 1u;                              // ADON
  ADC1->SQR1  = 0;                               // 1 conversion
  ADC1->SQR3  = 3;                               // channel 3 = PA3
  ADC1->SMPR2 = ((uint32_t)ADC_SMP_CODE << 9);
  delay(2);

  float conv = 12.0f + SMP_CYCLES[ADC_SMP_CODE];
  rateMax = 0.9f * adcClk / conv;
  if (rateMax > RATE_CAP) rateMax = RATE_CAP;
  arrMin = (uint32_t)ceilf(timClk / rateMax);

  TIM2->CR1 = 0;
  TIM2->PSC = 0;
  TIM2->CR2 = (2u << 4);                         // MMS = update -> TRGO
}

static float acq_config_rate(float want) {       // returns the real rate
  uint32_t arr = (uint32_t)(timClk / want + 0.5f);
  if (arr < arrMin) arr = arrMin;
  TIM2->CR1 &= ~1u;
  ADC1->CR2 &= ~(3u << 28);                      // no external trigger while we reload
  TIM2->ARR = arr - 1;
  TIM2->CNT = 0;
  TIM2->EGR = 1u;                                // UG
  TIM2->SR  = 0;
  return timClk / (float)arr;
}

static void acq_start(uint16_t* dst, uint32_t n) {
  TIM2->CR1 &= ~1u;
  ADC1->CR2 &= ~((3u << 28) | (1u << 8));        // EXTEN off, DMA off (re-arms after overrun)
  DMA2_Stream0->CR &= ~1u;
  while (DMA2_Stream0->CR & 1u) {}
  DMA2->LIFCR = 0x3Du;                           // clear stream-0 flags
  (void)ADC1->DR;
  ADC1->SR = 0;
  DMA2_Stream0->PAR  = (uint32_t)&ADC1->DR;
  DMA2_Stream0->M0AR = (uint32_t)dst;
  DMA2_Stream0->NDTR = n;
  // CH0, prio high, 16-bit both sides, MINC, periph->mem, EN
  DMA2_Stream0->CR = (2u << 16) | (1u << 13) | (1u << 11) | (1u << 10) | 1u;
  // DMA + DDS, TIM2 TRGO (EXTSEL=0110), rising edge, ADON
  ADC1->CR2 = (1u << 0) | (1u << 8) | (1u << 9) | (6u << 24) | (1u << 28);
  TIM2->CNT = 0;
  TIM2->SR  = 0;
  TIM2->CR1 |= 1u;
  capN = n;
}
static bool acq_done() { return (DMA2->LISR & (1u << 5)) != 0; }
static void acq_stop() {
  TIM2->CR1 &= ~1u;
  ADC1->CR2 = 1u;                                // ADON only (software mode)
  DMA2_Stream0->CR &= ~1u;
  while (DMA2_Stream0->CR & 1u) {}
  DMA2->LIFCR = 0x3Du;
}
static uint32_t acq_len_for(float rate) {
  float n = rate * 1.5f;
  if (n < 600.0f) n = 600.0f;
  if (n > (float)ACQ_MAX) n = (float)ACQ_MAX;
  return (uint32_t)n;
}
static float rate_for_tdiv(int idx) {
  float r = 35.0e6f / (float)T_DIV_US[idx];      // 1 sample per pixel
  return r > rateMax ? rateMax : r;
}

// ============================================================================
// SIGNAL PROCESSING
// ============================================================================

static Frame fr;
static float old_mean = 0;
static bool  have_old = false;

#define MIN_AMP_COUNTS  20       // ~0.18 V true with the 10.9:1 divider

static inline uint16_t med3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) b = c;
  return a > b ? a : b;
}
static void moving_avg(uint16_t* b, uint32_t n, uint8_t N) {
  uint16_t hist[16];
  uint32_t sum = 0;
  for (uint8_t i = 0; i < N; i++) { hist[i] = b[0]; sum += b[0]; }
  uint8_t pos = 0, mask = N - 1;
  for (uint32_t i = 0; i < n; i++) {
    uint16_t v = b[i];
    sum += (int32_t)v - (int32_t)hist[pos];
    hist[pos] = v;
    pos = (pos + 1) & mask;
    b[i] = sum / N;
  }
}
static void apply_filter(uint16_t* b, uint32_t n) {
  if (n < 4) return;
  switch (filt) {
    case 1: moving_avg(b, n, 4); break;
    case 2: moving_avg(b, n, 16); break;
    case 3: {
      uint16_t prev = b[0];
      for (uint32_t i = 1; i + 1 < n; i++) { uint16_t cur = b[i]; b[i] = med3(prev, cur, b[i + 1]); prev = cur; }
    } break;
    default: break;
  }
}

static bool is_digital(const uint16_t* b, uint32_t n, uint16_t mi, uint16_t ma) {
  uint32_t amp = ma - mi;
  if (amp < 40) return false;
  uint32_t band = amp * 12 / 100, near = 0;
  for (uint32_t i = 0; i < n; i++)
    if (b[i] <= mi + band || b[i] + band >= ma) near++;
  return near * 100 >= n * 90;
}

// Scan for threshold crossings with hysteresis.
//  freq mode (out != NULL)  : counts every edge, returns period stats
//  trigger mode (tf != NULL): returns the first matching edge position (float index)
static bool scan_edges(const uint16_t* b, uint32_t n, uint32_t from, uint32_t to,
                       float level, float hyst, bool rising_only,
                       float* tf, float* freq_out, float rate, bool digital) {
  float hi = level + hyst, lo = level - hyst;
  bool st = b[from] > level;
  int rises = 0;
  float firstR = 0, lastR = 0, prevEdge = -1, minPulse = 1e9f;
  if (to > n - 1) to = n - 1;
  for (uint32_t i = from + 1; i <= to; i++) {
    uint16_t v = b[i];
    float pos = -1; bool rise = false;
    if (!st && v > hi) {
      uint32_t j = i;
      while (j > from && b[j - 1] > level) j--;
      st = true;
      if (j > from) { pos = (j - 1) + (level - b[j - 1]) / (float)(b[j] - b[j - 1]); rise = true; }
    } else if (st && v < lo) {
      uint32_t j = i;
      while (j > from && b[j - 1] < level) j--;
      st = false;
      if (j > from) { pos = (j - 1) + ((float)b[j - 1] - level) / (float)(b[j - 1] - b[j]); }
    }
    if (pos < 0) continue;
    if (tf) {
      if (rise || !rising_only) { *tf = pos; return true; }
    } else {
      if (prevEdge >= 0 && pos - prevEdge < minPulse) minPulse = pos - prevEdge;
      prevEdge = pos;
      if (rise) { rises++; if (rises == 1) firstR = pos; lastR = pos; }
    }
  }
  if (tf) return false;
  float f = 0;
  if (rises >= 2 && lastR > firstR) f = (float)(rises - 1) / (lastR - firstR) * rate;
  else if (digital && minPulse < 1e8f) f = rate / (2.0f * minPulse);
  *freq_out = f;
  return f > 0;
}

static void analyze(const uint16_t* b, uint32_t n, float rate, Analysis& a) {
  uint16_t mi = 4095, ma = 0;
  uint32_t sum = 0;
  for (uint32_t i = 0; i < n; i++) {
    uint16_t v = b[i];
    if (v < mi) mi = v;
    if (v > ma) ma = v;
    sum += v;
  }
  a.minC = mi; a.maxC = ma; a.meanC = (float)sum / (float)n; a.freq = 0;
  uint32_t amp = ma - mi;
  a.digital = (mode == 2) || (mode == 0 && is_digital(b, n, mi, ma));
  if (amp >= MIN_AMP_COUNTS) {
    float level = (mi + ma) * 0.5f;
    float hyst = amp * 0.12f;
    if (hyst < 8.0f) hyst = 8.0f;
    float f;
    if (scan_edges(b, n, 0, n - 1, level, hyst, false, NULL, &f, rate, a.digital)) a.freq = f;
  }
}

static float cur_spp(float rate) { return rate * ((float)T_DIV_US[ti] * 1e-6f) / (float)DIV_X; }

// Returns true if the frame should be shown (always true unless Single is armed and nothing happened)
static bool process_capture(uint16_t* b, uint32_t n, float rate) {
  apply_filter(b, n);
  Analysis a;
  analyze(b, n, rate, a);

  if (single_armed) {
    float vpp = (a.maxC - a.minC) * k_volt;
    float m = a.meanC * k_volt;
    bool hit = (vpp > 0.3f) || (have_old && fabsf(m - old_mean) > 0.5f);
    old_mean = m; have_old = true;
    if (!hit) return false;
    single_armed = false;
    stop = true;
    menu_action = true;
  }

  fr.valid = true; fr.buf = b; fr.n = n; fr.rate = rate; fr.a = a; fr.hasTrig = false;

  float amp = a.maxC - a.minC;
  if (amp >= MIN_AMP_COUNTS) {
    float spp = cur_spp(rate);
    float pre = (float)(PRE_PX + toffset_px);
    float lo = ceilf(pre * spp);
    if (lo < 1.0f) lo = 1.0f;
    float hi = floorf((float)n - 2.0f - ((float)GRID_W - pre) * spp);
    if (hi > (float)n - 2.0f) hi = (float)n - 2.0f;
    if (lo < hi) {
      float level = (a.minC + a.maxC) * 0.5f;
      float hyst = amp * 0.10f; if (hyst < 8.0f) hyst = 8.0f;
      float tf;
      if (scan_edges(b, n, (uint32_t)lo, (uint32_t)hi, level, hyst, !a.digital, &tf, NULL, rate, a.digital)) {
        fr.hasTrig = true; fr.trig = tf;
      }
    }
  }
  return true;
}

// ============================================================================
// AUTOSCALE (blocking, ~5 ms - 1.1 s depending on the signal frequency)
// ============================================================================
static void run_autoscale() {
  acq_stop();
  capRunning = false;
  static const float rates[3] = {500000.0f, 20000.0f, 2000.0f};
  uint16_t* b = acqBuf[capIdx];
  Analysis a; a.freq = 0;
  float gmin = 4095, gmax = 0;
  for (int r = 0; r < 3; r++) {
    float want = rates[r] > rateMax ? rateMax : rates[r];
    float actual = acq_config_rate(want);
    uint32_t n = ACQ_MAX;
    acq_start(b, n);
    uint32_t t0 = millis(), tmax = (uint32_t)(1000.0f * n / actual) + 50;
    while (!acq_done() && millis() - t0 < tmax) {}
    acq_stop();
    analyze(b, n, actual, a);
    if (a.minC < gmin) gmin = a.minC;
    if (a.maxC > gmax) gmax = a.maxC;
    if (a.freq > 0) break;
  }
  float vpp = (gmax - gmin) * k_volt;
  float veff = vpp < 0.5f ? 0.5f : vpp;
  vi = N_VDIV - 1;
  for (uint32_t i = 0; i < N_VDIV; i++) if (veff <= 4.8f * V_DIV[i]) { vi = i; break; }
  vc = (gmax + gmin) * 0.5f * k_volt;

  if (a.freq > 0) {
    float need_us = 375000.0f / a.freq;            // ~3 periods across 8 divisions
    ti = N_TDIV - 1;
    for (uint32_t i = 0; i < N_TDIV; i++) if ((float)T_DIV_US[i] >= need_us) { ti = i; break; }
  } else {
    ti = 5;
  }
  toffset_px = 0;
  stop = false; single_armed = false;
}

// ============================================================================
// WAVEFORM -> PIXELS
// ============================================================================
static float   ccol[GRID_W];
static int16_t ycol[GRID_W];
static int     gnd_row = -1000;

static void build_columns() {
  float pxPerV = (float)DIV_Y / V_DIV[vi];
  float y0 = (float)(GRID_H / 2) + vc * pxPerV;
  gnd_row = (int)(y0 + 0.5f);
  if (!fr.valid) { for (int x = 0; x < GRID_W; x++) ycol[x] = -1; return; }
  float spp = cur_spp(fr.rate);
  float s0 = fr.hasTrig ? fr.trig - (float)(PRE_PX + toffset_px) * spp : -(float)toffset_px * spp;
  float kc = k_volt * pxPerV;
  for (int x = 0; x < GRID_W; x++) {
    float p = s0 + (float)x * spp;
    if (p < 0.0f || p >= (float)(fr.n - 1)) { ycol[x] = -1; ccol[x] = 0; continue; }
    uint32_t i = (uint32_t)p;
    float f = p - (float)i;
    float c = (float)fr.buf[i] + ((float)fr.buf[i + 1] - (float)fr.buf[i]) * f;
    ccol[x] = c;
    int y = (int)(y0 - c * kc + 0.5f);
    if (y < 0) y = 0;
    if (y > GRID_H - 1) y = GRID_H - 1;
    ycol[x] = (int16_t)y;
  }
}

static void render_strip(int k, uint16_t* s) {
  const int r0 = k * STRIP_H, r1 = r0 + STRIP_H - 1;
  uint32_t* w = (uint32_t*)s;
  for (int i = 0; i < STRIP_PX / 2; i++) w[i] = 0;

  for (int j = 0; j < STRIP_H; j++) {                       // horizontal grid lines
    int row = r0 + j;
    if (row > 0 && row % DIV_Y == 0) {
      uint16_t col = (row == GRID_H / 2) ? C_AXIS : C_GRID;
      for (int x = 0; x < GRID_W; x += 6) s[j * GRID_W + x] = col;
    }
  }
  for (int xl = DIV_X; xl < GRID_W; xl += DIV_X) {          // vertical grid lines
    uint16_t col = (xl == GRID_W / 2) ? C_AXIS : C_GRID;
    for (int j = 0; j < STRIP_H; j++) if (((r0 + j) % 6) == 0) s[j * GRID_W + xl] = col;
  }
  if (gnd_row >= r0 && gnd_row <= r1)                       // 0 V marker
    for (int x = 0; x < 8; x++) s[(gnd_row - r0) * GRID_W + x] = C_ORANGE;

  if (curs_on) {                                            // time cursors
    for (int c = 0; c < 2; c++)
      for (int j = 0; j < STRIP_H; j++) if (((r0 + j) & 3) < 2) s[j * GRID_W + cx[c]] = c ? C_GREEN : C_YELLOW;
  }

  for (int x = 0; x < GRID_W; x++) {                        // trace
    int ya = ycol[x];
    if (ya < 0) continue;
    int yb = (x + 1 < GRID_W && ycol[x + 1] >= 0) ? ycol[x + 1] : ya;
    int lo = ya < yb ? ya : yb, hi = ya < yb ? yb : ya;
    if (lo < r0) lo = r0;
    if (hi > r1) hi = r1;
    for (int y = lo; y <= hi; y++) s[(y - r0) * GRID_W + x] = C_CYAN;
  }
}

static void render_plot() {
  build_columns();
  lcd_window(GRID_X, GRID_Y, GRID_X + GRID_W - 1, GRID_Y + GRID_H - 1);
  lcd_stream_begin();
  for (int k = 0; k < GRID_H / STRIP_H; k++) {
    uint16_t* s = strip[k & 1];
    render_strip(k, s);                 // CPU renders while the previous strip is on the wire
    lcd_dma_wait();
    lcd_dma_start(s, STRIP_PX);
  }
  lcd_stream_end();
}

// ============================================================================
// TEXT (header / footer) through a small GFX canvas
// ============================================================================
static void print_tdiv(uint32_t us) {
  if (us >= 1000) { bar->print((unsigned long)(us / 1000)); bar->print("ms"); }
  else            { bar->print((unsigned long)us);          bar->print("us"); }
}
static void print_time(float s) {
  if (s < 1e-3f)      { bar->print(s * 1e6f, 1); bar->print("us"); }
  else if (s < 1.0f)  { bar->print(s * 1e3f, 2); bar->print("ms"); }
  else                { bar->print(s, 2);        bar->print("s"); }
}
static void print_freq(float f) {
  if (f <= 0.5f)         bar->print("---");
  else if (f >= 1000.0f) { bar->print(f / 1000.0f, 2); bar->print("kHz"); }
  else                   { bar->print(f, 1); bar->print("Hz"); }
}

static void draw_header() {
  bar->fillScreen(C_BLUE);
  bar->setTextColor(C_WHITE, C_BLUE);
  bar->setTextSize(1);
  bar->setCursor(4, 8);
  bar->print(single_armed ? "[WAIT]" : (stop ? "[STOP]" : "[RUN]"));
  if (fr.valid) {
    float vpp = (fr.a.maxC - fr.a.minC) * k_volt;
    bar->setCursor(46, 8);  bar->print("Vpp:"); bar->print(vpp, 2); bar->print("V");
    bar->setCursor(124, 8); bar->print("Avg:"); bar->print(fr.a.meanC * k_volt, 2); bar->print("V");
    bar->setCursor(204, 8); bar->print("F:"); print_freq(fr.a.freq);
    bar->setCursor(290, 8); bar->print(fr.a.digital ? "DIG" : "ANA");
  }
  lcd_push(0, 0, SCREEN_W, BAR_H, bar->getBuffer());
}

static void draw_footer() {
  bar->fillScreen(C_NAVY);
  bar->setTextSize(1);
  bar->setTextColor(C_YELLOW, C_NAVY);
  bar->setCursor(6, 3);
  bar->print("OPT: "); bar->print(OPT_NAME[opt]); bar->print("  ");
  switch (opt) {
    case Autoscale: bar->print("(+) Run"); break;
    case Vdiv:      bar->print(V_DIV[vi], 1); bar->print(" V/div"); break;
    case Sdiv:      print_tdiv(T_DIV_US[ti]); bar->print("/div"); break;
    case Offset:    bar->print(vc, 2); bar->print(" V"); break;
    case TOffset:   bar->print((int)toffset_px); bar->print(" px"); break;
    case Filter:    bar->print(FILTER_NAME[filt]); break;
    case Stop:      bar->print(stop ? "STOPPED" : "RUNNING"); break;
    case Mode:      bar->print(MODE_NAME[mode]); break;
    case Single:    bar->print(single_armed ? "ARMED" : "(+) Arm"); break;
    case Clear:     bar->print("(+) Clear cursors"); break;
    case Reset:     bar->print("(+) Defaults"); break;
    case Probe:     bar->print(probe, 2); bar->print("x"); break;
    case UpdateF:   bar->print(UPD_NAME[upd]); break;
    case Cursor1: case Cursor2: bar->print("(+/-) Move"); break;
    default: break;
  }
  bar->setTextColor(C_WHITE, C_NAVY);
  bar->setCursor(6, 13);
  if (curs_on && fr.valid) {
    float dx = (float)(cx[1] > cx[0] ? cx[1] - cx[0] : cx[0] - cx[1]);
    float dt = dx * ((float)T_DIV_US[ti] * 1e-6f) / (float)DIV_X;
    bar->print("C1:"); bar->print(ccol[cx[0]] * k_volt, 2);
    bar->print(" C2:"); bar->print(ccol[cx[1]] * k_volt, 2);
    bar->print(" dT:"); print_time(dt);
    if (dt > 0) { bar->print(" "); print_freq(1.0f / dt); }
  } else {
    bar->print("V:"); bar->print(V_DIV[vi], 1);
    bar->print(" T:"); print_tdiv(T_DIV_US[ti]);
    bar->print(" Flt:"); bar->print(FILTER_NAME[filt]);
    bar->print(" ");    bar->print(MODE_NAME[mode]);
    bar->print(" P:");  bar->print(probe, 1);
  }
  lcd_push(0, SCREEN_H - FOOT_H, SCREEN_W, FOOT_H, bar->getBuffer());
}

static void draw_static() {
  lcd_fill(0, 0, SCREEN_W, SCREEN_H, C_BLACK);
  lcd_fill(GRID_X - 1, GRID_Y - 1, GRID_W + 2, 1, C_WHITE);
  lcd_fill(GRID_X - 1, GRID_Y + GRID_H, GRID_W + 2, 1, C_WHITE);
  lcd_fill(GRID_X - 1, GRID_Y - 1, 1, GRID_H + 2, C_WHITE);
  lcd_fill(GRID_X + GRID_W, GRID_Y - 1, 1, GRID_H + 2, C_WHITE);
}

// ============================================================================
// BUTTONS (ISR latch + software lockout, same scheme as your sketch)
// ============================================================================
static volatile bool btnok = false, btnpl = false, btnmn = false, btnbk = false;
static volatile uint32_t t_ok = 0, t_pl = 0, t_mn = 0, t_bk = 0;
static void isr_ok()    { uint32_t n = millis(); if (n - t_ok > DEBOUNCE_MS) { btnok = true; t_ok = n; } }
static void isr_plus()  { uint32_t n = millis(); if (n - t_pl > DEBOUNCE_MS) { btnpl = true; t_pl = n; } }
static void isr_minus() { uint32_t n = millis(); if (n - t_mn > DEBOUNCE_MS) { btnmn = true; t_mn = n; } }
static void isr_back()  { uint32_t n = millis(); if (n - t_bk > DEBOUNCE_MS) { btnbk = true; t_bk = n; } }

static void reset_defaults() {
  vi = 3; ti = 5; vc = 2.5f; toffset_px = 0;
  filt = 0; mode = 0; upd = 0;
  probe = PROBE_DIV;
  k_volt = vdda / 4095.0f * probe;
  curs_on = false; cx[0] = 70; cx[1] = 210;
  stop = false; single_armed = false; have_old = false;
  fr.valid = false;
  restart_cap = true; full_clear = true;
}

static void adjust(int dir) {
  switch (opt) {
    case Autoscale: if (dir > 0) do_autoscale = true; break;
    case Vdiv:    vi = constrain(vi + dir, 0, (int)N_VDIV - 1); break;
    case Sdiv:    ti = constrain(ti + dir, 0, (int)N_TDIV - 1); restart_cap = true; break;
    case Offset:  vc = constrain(vc - dir * V_DIV[vi] * 0.2f, -100.0f, 100.0f); break;
    case TOffset: toffset_px = constrain(toffset_px + dir * 10, -300, 300); break;
    case Filter:  filt = (filt + dir + 4) % 4; break;
    case Stop:    stop = !stop; single_armed = false; restart_cap = true; break;
    case Mode:    mode = (mode + dir + 3) % 3; break;
    case Single:  if (dir > 0) { single_armed = true; stop = false; have_old = false; restart_cap = true; } break;
    case Clear:   if (dir > 0) { curs_on = false; full_clear = true; } break;
    case Reset:   if (dir > 0) reset_defaults(); break;
    case Probe:   probe = (probe > 5.0f) ? 1.0f : PROBE_DIV; k_volt = vdda / 4095.0f * probe; break;
    case UpdateF: upd = (upd + dir + 3) % 3; break;
    case Cursor1: cx[0] = constrain(cx[0] + dir * 5, 0, GRID_W - 1); curs_on = true; break;
    case Cursor2: cx[1] = constrain(cx[1] + dir * 5, 0, GRID_W - 1); curs_on = true; break;
    default: break;
  }
  ui_dirty = true; menu_action = true; hdr_dirty = true;
}

static void menu_handler() {
  if (btnok) { btnok = false; opt = (Option)((opt + 1) % OPTION_COUNT); if (opt == None) opt = Autoscale; menu_action = true; ui_dirty = true; }
  if (btnpl) { btnpl = false; adjust(+1); }
  if (btnmn) { btnmn = false; adjust(-1); }
  if (btnbk) { btnbk = false; opt = Stop; menu_action = true; ui_dirty = true; }
}

// ============================================================================
// SETUP / LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  bar = new GFXcanvas16(SCREEN_W, BAR_H);
  bar->setTextWrap(false);

  lcd_hw_init();
  lcd_init();
  adc_init();
  vdda = read_vdda();
  reset_defaults();

  pinMode(BUTTON_Ok,    INPUT_PULLUP);
  pinMode(BUTTON_Plus,  INPUT_PULLUP);
  pinMode(BUTTON_Minus, INPUT_PULLUP);
  pinMode(BUTTON_Back,  INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_Ok),    isr_ok,    FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_Plus),  isr_plus,  FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_Minus), isr_minus, FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_Back),  isr_back,  FALLING);

  draw_static();
  full_clear = false;
}

void loop() {
  static uint32_t next_cap_ms = 0, last_hdr_ms = 0;

  menu_handler();

  if (do_autoscale) { do_autoscale = false; run_autoscale(); ui_dirty = menu_action = hdr_dirty = true; restart_cap = true; new_frame = true; }
  if (restart_cap)  { restart_cap = false; acq_stop(); capRunning = false; }
  if (full_clear)   { full_clear = false; draw_static(); ui_dirty = menu_action = hdr_dirty = true; }

  // 1) finished capture -> analyse (the DMA is already idle, the other buffer is free)
  if (capRunning && acq_done()) {
    acq_stop();
    capRunning = false;
    if (process_capture(acqBuf[capIdx], capN, capRate)) {
      capIdx ^= 1;                     // frame owns this buffer, next capture uses the other one
      new_frame = true;
    }
    next_cap_ms = millis() + UPD_MS[upd];
  }

  // 2) start the next capture (runs in the background while we draw)
  if (!capRunning && (!stop || single_armed) && (int32_t)(millis() - next_cap_ms) >= 0) {
    capRate = acq_config_rate(rate_for_tdiv(ti));
    acq_start(acqBuf[capIdx], acq_len_for(capRate));
    capRunning = true;
  }

  // 3) draw
  if (new_frame || ui_dirty) {
    if (new_frame && millis() - last_hdr_ms > 250) hdr_dirty = true;
    render_plot();
    if (hdr_dirty)   { draw_header(); hdr_dirty = false; last_hdr_ms = millis(); }
    if (menu_action) { draw_footer(); menu_action = false; }
    new_frame = false;
    ui_dirty = false;
  }
}

// ESP32-S3 WiFi CSI presence sensor -> light, with 433 MHz RF remote sleep mode.
//
// Setup: the ESP8266 "CSI-Sensor" transmitter sits on the other side of the room. This S3
// joins its hotspot and pings it 50x/s; every reply gives a CSI reading (how the WiFi
// signal crossed the room). People change that signal.
//
// Two detectors:
//   * Motion   - fast fluctuation of the subcarrier amplitudes (walking, moving).
//   * Breathing - a slow regular 0.15-0.5 Hz wave (9-30 breaths/min) in the last 20 s,
//                 found with a small DFT. Keeps the light on for someone sitting still.
// Smart timer: light goes off 100 s after the last sign of a person; if the room has
// been busy (movement in 4 of the last 10 minutes) it waits 5 min instead.
//
// BOOT button:  short press = calibrate room (10 s to leave, 30 s scan)
//               hold 3 s    = learn RF remote
// LED: green = light on | red blink = needs calibration | orange blink = leave now |
//      orange = scanning | green blinks = done | red blinks = calibration failed |
//
// Serial (UART port) commands: c=calibrate l=learn s=sleep v=verbose t <v> b <v> d <sec>

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "freertos/FreeRTOS-Kernel"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"

#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"
#include "secrets.h"

// ---------- pins ----------
#define RGB_R_GPIO   15   // external bi-colour (red/green) status LED, each outer leg via 220 ohm
#define RGB_G_GPIO   16
#define RGB_B_GPIO   17   // unused with a bi-colour LED
#define RGB_COMMON_ANODE 1 // 0 = middle leg to GND, 1 = middle leg to 3V3
#define RELAY_GPIO   5    // the "light": external LED now (220 ohm), relay module later
#define RELAY_ACTIVE_LOW 1 // LED = 0. Most relay modules switch on LOW -> set 1 then
#define RF_GPIO      4    // IR receiver S pin (or 433 MHz receiver DATA)
#define BOOT_GPIO    0
#define BTN_GPIO     6    // external push button (to GND) on the outside of the box = same as BOOT

// ---------- tuning ----------
#define WIN            25         // motion window (~0.5 s of CSI)
#define MAX_SC         128
#define LEAVE_MS       10000      // time to leave the room
#define CALIB_MS       50000      // empty-room scan (long enough for a clean breathing baseline)
#define SHORT_DELAY_MS 100000     // off 100 s after last presence
#define BUSY_DELAY_MS  300000     // 5 min once the room has been busy
#define BR_HZ          5          // breathing sample rate
#define BR_N           100        // 20 s window
#define BR_SC          16         // subcarriers used for breathing

// ---------- CSI state ----------
static uint8_t  ap_mac[6];
static uint16_t lock_len;
static float    hist[WIN][MAX_SC];
static int      hist_idx, hist_cnt;
static volatile float last_score;
static volatile uint32_t csi_ok, ping_ok_n, ping_lost;
static float    br_acc[BR_SC]; static int br_acc_n;
static float    br_buf[BR_SC][BR_N]; static int br_idx, br_fill;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ---------- control state ----------
enum { ST_NEED_CAL, ST_LEAVE, ST_CAL, ST_RUN } state;
static int64_t state_t, last_presence_ms, last_rf_ms;
static float   thr_motion, thr_breath, breath_metric;
static double  m_sum, m_sq, m_max, b_sum, b_sq; static uint32_t m_n, b_n;
static bool    light_on, sleep_mode, verbose, learning;
static bool    act_min[10]; static int act_slot = -1;
static uint32_t rf_code;
static nvs_handle_t nvs;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

// ---------- external status LED: plain on/off, no PWM ----------
// (PWM switching noise on the 3V3 line blinds the IR receiver, so colours are steady
//  levels only: red, green, or both = orange.)
static const int led_pins[3] = {RGB_R_GPIO, RGB_G_GPIO, RGB_B_GPIO};
static void led_init(void) {
  for (int i = 0; i < 3; i++) {
    gpio_reset_pin(led_pins[i]);
    gpio_set_direction(led_pins[i], GPIO_MODE_OUTPUT);
    gpio_set_level(led_pins[i], RGB_COMMON_ANODE ? 1 : 0);
  }
}
static void led_rgb(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t v[3] = {r, g, b};
  for (int i = 0; i < 3; i++) {
    bool on = v[i] > 0;
    gpio_set_level(led_pins[i], RGB_COMMON_ANODE ? !on : on);
  }
}
static void flash(uint8_t r, uint8_t g, uint8_t b, int n) {
  for (int i = 0; i < n; i++) { led_rgb(r, g, b); vTaskDelay(pdMS_TO_TICKS(150)); led_rgb(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(150)); }
}
static void set_light(bool on) {
  if (on == light_on) return;
  light_on = on;
#if RELAY_GPIO >= 0
  gpio_set_level(RELAY_GPIO, (on ^ RELAY_ACTIVE_LOW) ? 1 : 0);
#endif
  printf(">>> LIGHT %s\n", on ? "ON" : "OFF");
}
static void led_update(void) {               // LED shows light state or setup status
  bool blink = (now_ms() / 300) % 2;
  switch (state) {
    case ST_NEED_CAL: led_rgb(blink ? 60 : 0, blink ? 0 : 60, 0); break;     // red/green alternating
    case ST_LEAVE:    led_rgb(blink ? 50 : 0, blink ? 18 : 0, 0); break;     // orange blink
    case ST_CAL:      led_rgb(40, 15, 0); break;                             // solid orange
    case ST_RUN:      led_rgb(0, 0, 0); break;      // the light itself is on its own LED/relay
  }
}

// ---------- 433 MHz decoder (EV1527 / PT2262 style remotes) ----------
static QueueHandle_t rf_q;
#define RF_MAXT 80
static volatile uint32_t rf_t[RF_MAXT];
static volatile int rf_n;
static volatile int64_t rf_last;
// IR remotes (NEC protocol, most TV / LED-strip remotes) via a 38 kHz IR receiver
// (KY-022 / VS1838B). Leader 9 ms + 4.5 ms, then 32 bits: 560 us mark + 560/1690 us space.
static volatile uint32_t rf_edges;
static volatile int ir_bits = -1;
static volatile uint32_t ir_code, ir_prev;
static inline void IRAM_ATTR ir_edge(uint32_t d) {
  if (d > 8000 && d < 10500) { ir_prev = 1; ir_bits = -2; return; }        // leader mark
  if (ir_bits == -2) {
    if (d > 3800 && d < 5200) { ir_bits = 0; ir_code = 0; ir_prev = 0; } // start of data
    else ir_bits = -1;                                                   // 2.25 ms = repeat
    return;
  }
  if (ir_bits < 0) return;
  ir_prev ^= 1;
  if (ir_prev == 1) {                                                    // this was a mark
    if (d < 300 || d > 900) ir_bits = -1;
    return;
  }
  if (d > 300 && d < 900) ir_code <<= 1;                                 // space = bit 0
  else if (d > 1300 && d < 2000) ir_code = (ir_code << 1) | 1;           // space = bit 1
  else { ir_bits = -1; return; }
  if (++ir_bits == 32) {
    uint32_t c = ir_code | 0x80000000u;   // mark as IR (different code space from 433 MHz)
    BaseType_t w = pdFALSE; xQueueSendFromISR(rf_q, &c, &w); if (w) portYIELD_FROM_ISR();
    ir_bits = -1;
  }
}

static void IRAM_ATTR rf_isr(void *arg) {
  int64_t t = esp_timer_get_time();
  uint32_t d = (uint32_t)(t - rf_last);
  rf_last = t;
  rf_edges++;
  ir_edge(d);
  if (d > 4000 && d < 20000) {                // sync gap ends a code
    int n = rf_n & ~1;
    if (n >= 24) {
      uint32_t sum = 0; for (int i = 0; i < n; i++) sum += rf_t[i];
      uint32_t pair = sum / (n / 2), code = 0; bool ok = true;
      for (int i = 0; i < n && ok; i += 2) {
        uint32_t a = rf_t[i], b = rf_t[i + 1], s = a + b;
        if (s < pair / 2 || s > pair * 3 / 2) ok = false;
        code = (code << 1) | (a > b ? 1 : 0);
      }
      if (ok && code) { BaseType_t w = pdFALSE; xQueueSendFromISR(rf_q, &code, &w); if (w) portYIELD_FROM_ISR(); }
    }
    rf_n = 0;
  } else if (d < 100 || d > 4000) rf_n = 0;
  else if (rf_n < RF_MAXT) rf_t[rf_n++] = d;
  else rf_n = 0;
}
static void io_init(void) {
  rf_q = xQueueCreate(8, sizeof(uint32_t));
  gpio_config_t io = {.pin_bit_mask = 1ULL << RF_GPIO, .mode = GPIO_MODE_INPUT, .intr_type = GPIO_INTR_ANYEDGE};
  gpio_config(&io);
  gpio_install_isr_service(0);
  gpio_isr_handler_add(RF_GPIO, rf_isr, NULL);
  gpio_config_t b = {.pin_bit_mask = (1ULL << BOOT_GPIO) | (1ULL << BTN_GPIO), .mode = GPIO_MODE_INPUT, .pull_up_en = 1};
  gpio_config(&b);
#if RELAY_GPIO >= 0
  gpio_set_direction(RELAY_GPIO, GPIO_MODE_OUTPUT_OD); gpio_set_level(RELAY_GPIO, RELAY_ACTIVE_LOW);
#endif
}

// ---------- CSI processing (WiFi task) ----------
static void csi_cb(void *ctx, wifi_csi_info_t *info) {
  if (memcmp(info->mac, ap_mac, 6) != 0) return;
  if (!lock_len) lock_len = info->len;
  if (info->len != lock_len) return;
  int pairs = info->len / 2; if (pairs > MAX_SC) pairs = MAX_SC;
  if (pairs < BR_SC + 12) return;
  const int8_t *b = info->buf;
  float amp[MAX_SC], m = 0;
  for (int i = 0; i < pairs; i++) { float im = b[2 * i], re = b[2 * i + 1]; amp[i] = sqrtf(re * re + im * im); m += amp[i]; }
  m /= pairs; if (m < 1) return;
  for (int i = 0; i < pairs; i++) hist[hist_idx][i] = amp[i] / m;
  // breathing accumulators (averaged down to 5 Hz in the main loop)
  int step = (pairs - 12) / BR_SC;
  portENTER_CRITICAL(&mux);
  for (int k = 0; k < BR_SC; k++) br_acc[k] += hist[hist_idx][6 + k * step];
  br_acc_n++;
  portEXIT_CRITICAL(&mux);
  hist_idx = (hist_idx + 1) % WIN;
  if (hist_cnt < WIN) hist_cnt++;
  csi_ok++;
  if (hist_cnt < WIN) return;
  float total = 0; int used = 0;
  for (int s = 2; s < pairs - 2; s++) {
    float mu = 0, sq = 0;
    for (int k = 0; k < WIN; k++) { mu += hist[k][s]; sq += hist[k][s] * hist[k][s]; }
    mu /= WIN; float var = sq / WIN - mu * mu;
    if (var > 0) { total += sqrtf(var); used++; }
  }
  if (used) { portENTER_CRITICAL(&mux); last_score = total / used * 1000.0f; portEXIT_CRITICAL(&mux); }
}

// Every 200 ms: push one averaged sample per subcarrier into the 20 s breathing buffer.
static void breath_sample(void) {
  float s[BR_SC]; int n;
  portENTER_CRITICAL(&mux);
  n = br_acc_n; memcpy(s, br_acc, sizeof s); memset(br_acc, 0, sizeof br_acc); br_acc_n = 0;
  portEXIT_CRITICAL(&mux);
  if (!n) return;
  for (int k = 0; k < BR_SC; k++) br_buf[k][br_idx] = s[k] / n;
  br_idx = (br_idx + 1) % BR_N;
  if (br_fill < BR_N) br_fill++;
}
// Breathing metric: how much one 0.15-0.5 Hz frequency stands out from the rest
// of the spectrum (0.1-2.5 Hz). ~1-3 for noise, clearly higher with a regular breath.
static float breath_compute(void) {
  if (br_fill < BR_N) return 0;
  float best[BR_SC];
  for (int k = 0; k < BR_SC; k++) {
    float x[BR_N], mu = 0;
    for (int i = 0; i < BR_N; i++) { x[i] = br_buf[k][(br_idx + i) % BR_N]; mu += x[i]; }
    mu /= BR_N;
    float slope = (x[BR_N - 1] - x[0]) / (BR_N - 1);          // remove drift
    for (int i = 0; i < BR_N; i++) x[i] -= mu + slope * (i - (BR_N - 1) / 2.0f);
    float band_peak = 0, all = 0; int cnt = 0;
    for (int f = 2; f <= 50; f++) {                            // bin f = f/20 Hz
      float re = 0, im = 0;
      for (int i = 0; i < BR_N; i++) { float a = 2 * M_PI * f * i / BR_N; re += x[i] * cosf(a); im -= x[i] * sinf(a); }
      float p = re * re + im * im;
      all += p; cnt++;
      if (f >= 3 && f <= 10 && p > band_peak) band_peak = p;   // 0.15-0.5 Hz
    }
    best[k] = all > 0 ? band_peak / (all / cnt) : 0;
  }
  // average of the 4 most responsive subcarriers
  for (int i = 0; i < 4; i++) for (int j = i + 1; j < BR_SC; j++) if (best[j] > best[i]) { float t = best[i]; best[i] = best[j]; best[j] = t; }
  return (best[0] + best[1] + best[2] + best[3]) / 4;
}

// ---------- WiFi: join the transmitter, ping it 50x/s ----------
static volatile bool got_ip;
static esp_ip4_addr_t gw_ip;
static void wifi_evt(void *arg, esp_event_base_t base, int32_t id, void *data) {
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) esp_wifi_connect();
  else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) { gw_ip = ((ip_event_got_ip_t *)data)->ip_info.gw; got_ip = true; }
}
static void ping_ok(esp_ping_handle_t h, void *a) { ping_ok_n++; }
static void ping_to(esp_ping_handle_t h, void *a) { ping_lost++; }
static void wifi_start(void) {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_sta();
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  esp_wifi_set_storage(WIFI_STORAGE_RAM);
  esp_wifi_set_mode(WIFI_MODE_STA);
  esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_evt, NULL);
  esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_evt, NULL);
  wifi_config_t wc = {0};
  strcpy((char *)wc.sta.ssid, WIFI_SSID);
  strcpy((char *)wc.sta.password, WIFI_PASS);
  esp_wifi_set_config(WIFI_IF_STA, &wc);
  ESP_ERROR_CHECK(esp_wifi_start());
  esp_wifi_set_ps(WIFI_PS_NONE);
  printf("Connecting to transmitter '%s'...\n", WIFI_SSID);
  esp_wifi_connect();
  int64_t t0 = now_ms();
  while (!got_ip) {
    vTaskDelay(pdMS_TO_TICKS(100));
    led_rgb(((now_ms() / 500) % 2) ? 0 : 40, 0, 0);            // red blink = no transmitter
    if (now_ms() - t0 > 15000) { printf("  still searching - is the transmitter powered?\n"); t0 = now_ms(); }
  }
  led_rgb(0, 0, 0);
  wifi_ap_record_t ap; esp_wifi_sta_get_ap_info(&ap);
  memcpy(ap_mac, ap.bssid, 6);
  printf("Connected to transmitter ch%d %d dBm\n", ap.primary, ap.rssi);

  wifi_csi_config_t csi = {.lltf_en = true, .htltf_en = true, .stbc_htltf2_en = true, .ltf_merge_en = true};
  esp_wifi_set_csi_config(&csi);
  esp_wifi_set_csi_rx_cb(csi_cb, NULL);
  esp_wifi_set_csi(true);

  esp_ping_config_t pc = ESP_PING_DEFAULT_CONFIG();
  pc.target_addr.type = IPADDR_TYPE_V4;
  pc.target_addr.u_addr.ip4.addr = gw_ip.addr;
  pc.count = ESP_PING_COUNT_INFINITE;
  pc.interval_ms = 20; pc.timeout_ms = 1000; pc.data_size = 16;
  esp_ping_callbacks_t cb = {.on_ping_success = ping_ok, .on_ping_timeout = ping_to};
  esp_ping_handle_t h;
  if (esp_ping_new_session(&pc, &cb, &h) == ESP_OK) esp_ping_start(h);
}

// ---------- calibration ----------
static void begin_setup(void) {
  state = ST_LEAVE; state_t = now_ms(); set_light(false);
  printf("CALIBRATION: leave the room now (10 s)...\n");
}
static void save_cal(void) {
  nvs_set_u32(nvs, "thr", (uint32_t)(thr_motion * 100));
  nvs_set_u32(nvs, "bthr", (uint32_t)(thr_breath * 100));
  nvs_commit(nvs);
}
static void calib_step(float score, int64_t t) {
  if (state == ST_LEAVE && t - state_t > LEAVE_MS) {
    state = ST_CAL; state_t = t; m_sum = m_sq = m_max = b_sum = b_sq = 0; m_n = b_n = 0;
    printf("Scanning the empty room for %d s...\n", CALIB_MS / 1000);
  } else if (state == ST_CAL) {
    if (score > 0) { m_sum += score; m_sq += score * score; m_n++; if (score > m_max) m_max = score; }
    if (t - state_t < CALIB_MS) return;
    double mm = m_n ? m_sum / m_n : 0, ms = m_n ? sqrt(fmax(0, m_sq / m_n - mm * mm)) : 0;
    double bm = b_n ? b_sum / b_n : 0, bs = b_n ? sqrt(fmax(0, b_sq / b_n - bm * bm)) : 0;
    printf("Scan result: motion mean=%.1f sd=%.1f max=%.1f | breath mean=%.2f sd=%.2f (n=%lu)\n",
           mm, ms, m_max, bm, bs, (unsigned long)b_n);
    bool bad = m_n < 100 || ms > mm * 0.6 || m_max > mm * 3.5;
    if (bad) {
      printf("CALIBRATION FAILED - someone moved or no signal. Press BOOT to try again.\n");
      flash(80, 0, 0, 6);
      state = (thr_motion > 0) ? ST_RUN : ST_NEED_CAL;
      return;
    }
    thr_motion = fmax(mm + 2.5 * ms + mm * 0.05, mm * 1.6);   // margin: empty room drifts ~30%
    thr_breath = fmax(bm + 3 * bs, bm * 1.4);                 // test: empty ~4.6, sitting ~8
    save_cal();
    printf("CALIBRATION OK: motion threshold=%.1f breathing threshold=%.2f (saved)\n", thr_motion, thr_breath);
    flash(0, 80, 0, 3);
    state = ST_RUN; last_presence_ms = 0;
  }
}

// ---------- inputs ----------
static void set_sleep(bool on) {
  sleep_mode = on;
  printf(">>> SLEEP MODE %s\n", on ? "ON (detection paused)" : "OFF (detection active)");
  if (on) { set_light(false); flash(80, 0, 0, 2); } else { flash(0, 80, 0, 2); last_presence_ms = now_ms(); if (state == ST_RUN) set_light(true); }
}
static void handle_button_rf(void) {
  static int64_t press = 0;
  if (gpio_get_level(BOOT_GPIO) == 0 || gpio_get_level(BTN_GPIO) == 0) {
    if (!press) press = now_ms();
    else if (!learning && now_ms() - press > 3000) { learning = true; printf("LEARN: press the remote button now...\n"); flash(80, 40, 0, 3); }
  } else {
    if (press && !learning && now_ms() - press > 50 && now_ms() - press < 1000) begin_setup();
    press = 0;
  }
  uint32_t code;
  while (xQueueReceive(rf_q, &code, 0) == pdTRUE) {
    if (learning) {
      rf_code = code; learning = false; nvs_set_u32(nvs, "rf", rf_code); nvs_commit(nvs);
      printf("LEARNED remote code %lu\n", (unsigned long)rf_code); flash(0, 80, 0, 3); continue;
    }
    printf("%s remote code: %08lX%s\n", (code & 0x80000000u) ? "IR" : "433MHz", (unsigned long)code,
           code == rf_code ? " (sleep button)" : "");
    if (code == rf_code) {
      if (now_ms() - last_rf_ms > 1500) set_sleep(!sleep_mode);
      last_rf_ms = now_ms();                                    // remotes repeat while held
    }
  }
}
static void handle_serial(void) {
  static char line[32]; static int n;
  uint8_t c;
  while (uart_read_bytes(UART_NUM_0, &c, 1, 0) == 1) {
    if (c != '\n' && c != '\r') { if (n < 31) line[n++] = c; continue; }
    line[n] = 0; n = 0;
    if (!strcmp(line, "c")) begin_setup();
    else if (!strcmp(line, "l")) { learning = true; printf("LEARN: press the remote button now...\n"); }
    else if (!strcmp(line, "s")) set_sleep(!sleep_mode);
    else if (!strcmp(line, "v")) verbose = !verbose;
    else if (line[0] == 't' && line[1] == ' ') { thr_motion = atof(line + 2); save_cal(); }
    else if (line[0] == 'b' && line[1] == ' ') { thr_breath = atof(line + 2); save_cal(); }
  }
}

// Room is "busy" when movement happened in at least 4 of the last 10 minutes.
static bool room_busy(int64_t t) {
  int slot = (t / 60000) % 10;
  if (slot != act_slot) { act_slot = slot; act_min[slot] = false; }
  int c = 0; for (int i = 0; i < 10; i++) c += act_min[i];
  return c >= 4;
}

void app_main(void) {
  uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);
  uart_vfs_dev_use_driver(UART_NUM_0);
  setvbuf(stdout, NULL, _IONBF, 0);
  esp_log_level_set("*", ESP_LOG_WARN);
  if (nvs_flash_init() != ESP_OK) { nvs_flash_erase(); nvs_flash_init(); }
  nvs_open("presence", NVS_READWRITE, &nvs);
  uint32_t v;
  if (nvs_get_u32(nvs, "rf", &v) == ESP_OK) rf_code = v;
  if (nvs_get_u32(nvs, "bthr", &v) == ESP_OK) thr_breath = v / 100.0f;
  if (thr_breath > 0 && nvs_get_u32(nvs, "thr", &v) == ESP_OK) thr_motion = v / 100.0f;   // only trust new-format cal

  printf("\n=== CSI presence sensor ===\n");
  led_init(); led_rgb(0, 0, 0);
  io_init();
  // Power-up self-test: status LED red, green, orange; then the light LED.
  printf("LED test: RED (GPIO %d)\n", RGB_R_GPIO);   led_rgb(80, 0, 0);  vTaskDelay(pdMS_TO_TICKS(1500));
  printf("LED test: GREEN (GPIO %d)\n", RGB_G_GPIO); led_rgb(0, 80, 0);  vTaskDelay(pdMS_TO_TICKS(1500));
  printf("LED test: ORANGE (both)\n");               led_rgb(50, 18, 0); vTaskDelay(pdMS_TO_TICKS(1500));
  led_rgb(0, 0, 0);
  printf("LED test: LIGHT (GPIO %d)\n", RELAY_GPIO);
  gpio_set_level(RELAY_GPIO, !RELAY_ACTIVE_LOW); vTaskDelay(pdMS_TO_TICKS(1500));
  gpio_set_level(RELAY_GPIO, RELAY_ACTIVE_LOW);
  printf("Remote: %s\n", rf_code ? "learned" : "not learned (hold BOOT 3 s, then press remote)");
  wifi_start();

  if (thr_motion > 0) { state = ST_RUN; printf("Using saved calibration: motion=%.1f breathing=%.2f\n", thr_motion, thr_breath); }
  else { state = ST_NEED_CAL; printf("Not calibrated yet: press BOOT once, then leave the room.\n"); }

  int64_t last_print = 0, last_br = 0, last_brc = 0; uint32_t last_pk = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(50));
    handle_serial();
    handle_button_rf();
    int64_t t = now_ms();
    float score; portENTER_CRITICAL(&mux); score = last_score; portEXIT_CRITICAL(&mux);

    if (t - last_br >= 1000 / BR_HZ) { last_br = t; breath_sample(); }
    if (t - last_brc >= 2000) {
      last_brc = t; { float raw = breath_compute(); if (raw > 0) breath_metric = breath_metric > 0 ? breath_metric * 0.85f + raw * 0.15f : raw; }   // smoothed over ~15 s
      // breathing stats only from windows fully inside the empty-room scan
      if (state == ST_CAL && t - state_t > BR_N * 1000 / BR_HZ + 10000 && breath_metric > 0) {
        b_sum += breath_metric; b_sq += breath_metric * breath_metric; b_n++;
      }
    }

    if (state == ST_LEAVE || state == ST_CAL) calib_step(score, t);
    else if (state == ST_RUN && !sleep_mode) {
      bool moving = score > thr_motion;
      bool breathing = thr_breath > 0 && breath_metric > thr_breath && score < thr_motion * 1.5;
      bool busy = room_busy(t);
      if (moving) { last_presence_ms = t; act_min[act_slot] = true; set_light(true); }
      else if (breathing && light_on) last_presence_ms = t;    // still person keeps it on
      uint32_t delay = busy ? BUSY_DELAY_MS : SHORT_DELAY_MS;
      if (light_on && t - last_presence_ms > delay) set_light(false);
    }
    led_update();

    if (t - last_print >= (verbose ? 500 : 2000)) {
      uint32_t pk = csi_ok;
      printf("boot=%s pin4=%d edges=%lu | ", gpio_get_level(BOOT_GPIO) ? "up" : "DOWN", gpio_get_level(RF_GPIO), (unsigned long)rf_edges);
      printf("%s motion=%6.1f/%-6.1f breath=%5.2f/%-5.2f csi/s=%3lu lost=%lu light=%s%s%s\n",
             state == ST_RUN ? "     " : state == ST_CAL ? "[CAL]" : state == ST_LEAVE ? "[GO!]" : "[SET]",
             score, thr_motion, breath_metric, thr_breath,
             (unsigned long)((pk - last_pk) * 1000 / (t - last_print)), (unsigned long)ping_lost,
             light_on ? "ON " : "OFF", room_busy(t) ? " [busy]" : "", sleep_mode ? " [SLEEP]" : "");
      last_pk = pk; last_print = t;
    }
  }
}

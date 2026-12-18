// The 10.1" screen (800 x 1280, portrait), LVGL 9 through the Waveshare board support package.
// First step: status strip (LoRa, GPS, compass, microSD) and the instruments. The chart comes next.
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lvgl.h"
#include "nav.h"

#define C_BG 0x0B1622
#define C_TILE 0x13263A
#define C_LINE 0x24415E
#define C_TEXT 0xE8F1F8
#define C_DIM 0x7F97AD
#define C_OK 0x2ECC71
#define C_WARN 0xF5A623
#define C_OFF 0x55657A

static const char* TAG = "ui";

static lv_obj_t *lblClock, *lblFoot;
static lv_obj_t *pillLora, *pillGps, *pillImu, *pillSd;
static lv_obj_t *valSog, *valCog, *valHdg, *valRoll, *valRot, *valLora, *subLora;
static lv_obj_t *valLat, *valLon, *subPos;

static lv_obj_t* make_tile(lv_obj_t* parent, const char* title, lv_obj_t** value, lv_obj_t** sub) {
  lv_obj_t* t = lv_obj_create(parent);
  lv_obj_set_style_bg_color(t, lv_color_hex(C_TILE), 0);
  lv_obj_set_style_border_color(t, lv_color_hex(C_LINE), 0);
  lv_obj_set_style_border_width(t, 2, 0);
  lv_obj_set_style_radius(t, 18, 0);
  lv_obj_set_style_pad_all(t, 18, 0);
  lv_obj_clear_flag(t, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_t* l = lv_label_create(t);
  lv_label_set_text(l, title);
  lv_obj_set_style_text_color(l, lv_color_hex(C_DIM), 0);
  lv_obj_set_style_text_font(l, &lv_font_montserrat_28, 0);
  lv_obj_align(l, LV_ALIGN_TOP_LEFT, 0, 0);
  *value = lv_label_create(t);
  lv_label_set_text(*value, "--");
  lv_obj_set_style_text_color(*value, lv_color_hex(C_TEXT), 0);
  lv_obj_set_style_text_font(*value, &lv_font_montserrat_48, 0);
  lv_obj_align(*value, LV_ALIGN_CENTER, 0, 10);
  if(sub) {
    *sub = lv_label_create(t);
    lv_label_set_text(*sub, "");
    lv_obj_set_style_text_color(*sub, lv_color_hex(C_DIM), 0);
    lv_obj_set_style_text_font(*sub, &lv_font_montserrat_20, 0);
    lv_obj_align(*sub, LV_ALIGN_BOTTOM_MID, 0, 0);
  }
  return t;
}

static lv_obj_t* make_pill(lv_obj_t* parent, const char* text) {
  lv_obj_t* p = lv_label_create(parent);
  lv_label_set_text(p, text);
  lv_obj_set_style_text_font(p, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(p, lv_color_hex(C_BG), 0);
  lv_obj_set_style_bg_opa(p, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(p, lv_color_hex(C_OFF), 0);
  lv_obj_set_style_radius(p, 20, 0);
  lv_obj_set_style_pad_hor(p, 18, 0);
  lv_obj_set_style_pad_ver(p, 8, 0);
  return p;
}

static void pill_set(lv_obj_t* p, uint32_t color, const char* text) {
  lv_obj_set_style_bg_color(p, lv_color_hex(color), 0);
  lv_label_set_text(p, text);
}

// 45.6512 -> "45°39.072' N"
static void fmt_coord(char* out, size_t n, double v, bool isLat) {
  char h = isLat ? (v >= 0 ? 'N' : 'S') : (v >= 0 ? 'E' : 'W');
  v = fabs(v);
  int d = (int)v;
  double m = (v - d) * 60.0;
  snprintf(out, n, isLat ? "%02d°%06.3f' %c" : "%03d°%06.3f' %c", d, m, h);
}

// lv_label_set_text_fmt goes through LVGL's own printf, built without floats ("f kn"): use the C library
static void label_fmt(lv_obj_t* l, const char* fmt, ...) {
  char b[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  lv_label_set_text(l, b);
}

static bool fresh(int64_t lastUs, int64_t now, int64_t maxUs) {
  return lastUs && now - lastUs < maxUs;
}

static void refresh(lv_timer_t* t) {
  nav_state_t s = nav_snapshot();
  int64_t now = esp_timer_get_time();
  char b[64], c[64];

  if(s.utcValid) label_fmt(lblClock, "%02d:%02d:%02d UTC", s.utcH, s.utcM, s.utcS);

  // Status strip
  if(s.modemReady) pill_set(pillLora, C_OK, "LoRa");
  else if(s.modemLastUs) pill_set(pillLora, C_WARN, "LoRa ?");
  else pill_set(pillLora, C_OFF, "LoRa: nessun modem");
  bool gpsOn = fresh(s.gpsLastUs, now, 5000000);
  if(gpsOn && s.gpsFix) { snprintf(b, sizeof(b), "GPS %d sat", s.sats); pill_set(pillGps, C_OK, b); }
  else if(gpsOn) pill_set(pillGps, C_WARN, "GPS senza fix");
  else pill_set(pillGps, C_OFF, "GPS");
  bool imuOn = fresh(s.imuLastUs, now, 3000000);
  if(imuOn && s.hdgValid) { snprintf(b, sizeof(b), "Bussola cal %d", s.imuCal); pill_set(pillImu, C_OK, b); }
  else if(imuOn) pill_set(pillImu, C_WARN, "Bussola senza prua");
  else pill_set(pillImu, C_OFF, "Bussola");
  if(s.sdOk) { snprintf(b, sizeof(b), "SD %lu", (unsigned long)s.boxLines); pill_set(pillSd, C_OK, b); }
  else pill_set(pillSd, C_OFF, "SD assente");

  // Instruments
  bool fix = gpsOn && s.gpsFix;
  if(fix) label_fmt(valSog, "%.1f kn", s.sog); else lv_label_set_text(valSog, "--");
  if(fix && s.cog >= 0) label_fmt(valCog, "%03d°", (int)lroundf(s.cog) % 360); else lv_label_set_text(valCog, "--");
  bool hdgOn = imuOn && s.hdgValid && fresh(s.imuLastUs, now, 3000000);
  if(hdgOn) label_fmt(valHdg, "%03d°", (int)lroundf(s.hdg) % 360); else lv_label_set_text(valHdg, "--");
  if(imuOn) {
    label_fmt(valRoll, "%d° %s", (int)lroundf(fabsf(s.roll)), s.roll > 0.5f ? "dr" : (s.roll < -0.5f ? "sx" : ""));
    label_fmt(valRot, "%+d°/min", (int)lroundf(s.rot));
  } else {
    lv_label_set_text(valRoll, "--");
    lv_label_set_text(valRot, "--");
  }
  label_fmt(valLora, "%lu", (unsigned long)s.rxPackets);
  if(s.rxPackets) label_fmt(subLora, "ultimo %d dBm, SNR %.1f", s.lastRssi, s.lastSnr);
  else lv_label_set_text(subLora, s.modemReady ? "in ascolto" : "");

  if(fix) {
    fmt_coord(b, sizeof(b), s.lat, true);
    fmt_coord(c, sizeof(c), s.lon, false);
    lv_label_set_text(valLat, b);
    lv_label_set_text(valLon, c);
    label_fmt(subPos, "HDOP %.1f", s.hdop);
  } else {
    lv_label_set_text(valLat, "--");
    lv_label_set_text(valLon, "--");
    lv_label_set_text(subPos, gpsOn ? "in attesa del fix" : "nessun GPS dal modem");
  }

  if(s.modemReady)
    label_fmt(lblFoot, "Navigate Core Basic P4 %s  -  modem %s via %s, nodo %08lX, %.3f MHz", NAV_VERSION,
                          s.modemVersion, s.modemVia, (unsigned long)s.modemId, s.loraMhz);
  else
    label_fmt(lblFoot, "Navigate Core Basic P4 %s  -  Heltec: porta USB-A o pin TX GPIO%d, RX GPIO%d", NAV_VERSION,
                          CONFIG_NAV_MODEM_UART_TX, CONFIG_NAV_MODEM_UART_RX);
}

static void build(void) {
  lv_obj_t* scr = lv_screen_active();
  lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
  lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

  // Header
  lv_obj_t* title = lv_label_create(scr);
  lv_label_set_text(title, "Navigate");
  lv_obj_set_style_text_font(title, &lv_font_montserrat_48, 0);
  lv_obj_set_style_text_color(title, lv_color_hex(C_TEXT), 0);
  lv_obj_align(title, LV_ALIGN_TOP_LEFT, 30, 24);
  lblClock = lv_label_create(scr);
  lv_label_set_text(lblClock, "--:--:-- UTC");
  lv_obj_set_style_text_font(lblClock, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(lblClock, lv_color_hex(C_DIM), 0);
  lv_obj_align(lblClock, LV_ALIGN_TOP_RIGHT, -30, 36);

  // Status strip
  lv_obj_t* strip = lv_obj_create(scr);
  lv_obj_remove_style_all(strip);
  lv_obj_set_size(strip, 760, 60);
  lv_obj_align(strip, LV_ALIGN_TOP_MID, 0, 100);
  lv_obj_set_flex_flow(strip, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(strip, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  pillLora = make_pill(strip, "LoRa");
  pillGps = make_pill(strip, "GPS");
  pillImu = make_pill(strip, "Bussola");
  pillSd = make_pill(strip, "SD");

  // Instruments: 2 columns x 3 rows
  lv_obj_t* grid = lv_obj_create(scr);
  lv_obj_remove_style_all(grid);
  lv_obj_set_size(grid, 760, 790);
  lv_obj_align(grid, LV_ALIGN_TOP_MID, 0, 180);
  static int32_t cols[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
  static int32_t rows[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
  lv_obj_set_grid_dsc_array(grid, cols, rows);
  lv_obj_set_style_pad_column(grid, 20, 0);
  lv_obj_set_style_pad_row(grid, 20, 0);
  struct { const char* t; lv_obj_t** v; lv_obj_t** s; } tiles[] = {
    {"VELOCITA'", &valSog, NULL}, {"ROTTA", &valCog, NULL},
    {"PRUA", &valHdg, NULL},      {"SBANDAMENTO", &valRoll, NULL},
    {"ACCOSTATA", &valRot, NULL}, {"PACCHETTI LORA", &valLora, &subLora},
  };
  for(int i = 0; i < 6; i++) {
    lv_obj_t* t = make_tile(grid, tiles[i].t, tiles[i].v, tiles[i].s);
    lv_obj_set_grid_cell(t, LV_GRID_ALIGN_STRETCH, i % 2, 1, LV_GRID_ALIGN_STRETCH, i / 2, 1);
  }

  // Position
  lv_obj_t* pos = make_tile(scr, "POSIZIONE", &valLat, &subPos);
  lv_obj_set_size(pos, 760, 230);
  lv_obj_align(pos, LV_ALIGN_TOP_MID, 0, 990);
  lv_obj_set_style_text_font(valLat, &lv_font_montserrat_48, 0);
  lv_obj_align(valLat, LV_ALIGN_LEFT_MID, 0, -12);
  valLon = lv_label_create(pos);
  lv_label_set_text(valLon, "--");
  lv_obj_set_style_text_font(valLon, &lv_font_montserrat_48, 0);
  lv_obj_set_style_text_color(valLon, lv_color_hex(C_TEXT), 0);
  lv_obj_align(valLon, LV_ALIGN_LEFT_MID, 0, 50);
  lv_obj_align(subPos, LV_ALIGN_TOP_RIGHT, 0, 4);

  lblFoot = lv_label_create(scr);
  lv_obj_set_style_text_font(lblFoot, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(lblFoot, lv_color_hex(C_DIM), 0);
  lv_label_set_text(lblFoot, "");
  lv_obj_align(lblFoot, LV_ALIGN_BOTTOM_MID, 0, -16);

  lv_timer_create(refresh, 250, NULL);
  refresh(NULL);
}

void ui_start(void) {
  lv_display_t* disp = bsp_display_start();
  if(!disp) {
    ESP_LOGE(TAG, "screen did not start");
    return;
  }
  bsp_display_backlight_on();
  bsp_display_lock(0);
  build();
  bsp_display_unlock();
  ESP_LOGI(TAG, "screen ready");
}

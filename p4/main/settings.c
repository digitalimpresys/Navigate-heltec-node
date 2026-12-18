// Settings kept in flash (NVS namespace "nav"), changed from the Settings page of the screen.
#include <stdio.h>
#include <string.h>
#include "bsp/esp-bsp.h"
#include "nvs.h"
#include "nav.h"

// Collision alarm profiles, the same as Navigate Core Basic on the Heltec: passing distance and warning time
const float ALARM_CPA_NM[4] = {0.05f, 0.1f, 0.5f, 1.0f};
const uint16_t ALARM_TCPA_MIN[4] = {2, 5, 10, 20};

static nav_settings_t cur = {
  .name = "",
  .share = true,
  .rotation = 0,
  .alarmProfile = 1,
  .alarmRangeNm = 3,
  .zoom = 12,
  .brightness = 100,
};
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void settings_load(void) {
  nvs_handle_t h;
  if(nvs_open("nav", NVS_READONLY, &h) != ESP_OK) return;
  nav_settings_t s = cur;
  size_t len = sizeof(s.name);
  nvs_get_str(h, "name", s.name, &len);
  uint8_t v;
  if(nvs_get_u8(h, "share", &v) == ESP_OK) s.share = v != 0;
  if(nvs_get_u8(h, "rot", &v) == ESP_OK && v <= 2) s.rotation = v;
  if(nvs_get_u8(h, "aprof", &v) == ESP_OK && v <= 3) s.alarmProfile = v;
  if(nvs_get_u8(h, "range", &v) == ESP_OK && (v == 0 || v == 3 || v == 6 || v == 12)) s.alarmRangeNm = v;
  if(nvs_get_u8(h, "zoom", &v) == ESP_OK && v >= 3 && v <= 18) s.zoom = v;
  if(nvs_get_u8(h, "bright", &v) == ESP_OK && v >= 10 && v <= 100) s.brightness = v;
  if(nvs_get_u8(h, "up", &v) == ESP_OK && v <= 2) s.chartUp = v;
  nvs_close(h);
  portENTER_CRITICAL(&mux);
  cur = s;
  portEXIT_CRITICAL(&mux);
}

nav_settings_t settings_get(void) {
  portENTER_CRITICAL(&mux);
  nav_settings_t s = cur;
  portEXIT_CRITICAL(&mux);
  return s;
}

void settings_set(const nav_settings_t* s) {
  portENTER_CRITICAL(&mux);
  cur = *s;
  cur.name[NAV_NAME_LEN - 1] = '\0';
  portEXIT_CRITICAL(&mux);
  nvs_handle_t h;
  if(nvs_open("nav", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_str(h, "name", s->name);
  nvs_set_u8(h, "share", s->share);
  nvs_set_u8(h, "rot", s->rotation);
  nvs_set_u8(h, "aprof", s->alarmProfile);
  nvs_set_u8(h, "range", s->alarmRangeNm);
  nvs_set_u8(h, "zoom", s->zoom);
  nvs_set_u8(h, "bright", s->brightness);
  nvs_set_u8(h, "up", s->chartUp);
  nvs_commit(h);
  nvs_close(h);
}

void settings_boat_name(char* out) {
  nav_settings_t s = settings_get();
  if(s.name[0]) {
    strncpy(out, s.name, NAV_NAME_LEN - 1);
    out[NAV_NAME_LEN - 1] = '\0';
  } else {
    nav_state_t n = nav_snapshot();
    snprintf(out, NAV_NAME_LEN, "P4-%04X", (unsigned)(n.modemId & 0xFFFF));
  }
}

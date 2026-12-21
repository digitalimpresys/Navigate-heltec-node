// Settings kept in flash (NVS namespace "nav"), changed from the Settings page of the screen.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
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
  .showLora = true,
  .showAis = true,
  .radarRange = 2,
  .wifiSsid = "",
  .wifiPass = "",
  .aisHost = "192.168.1.100",
  .aisPort = 2000,
  .udpPort = 10110,
  .gpsHost = "",
  .soundOn = true,
  .volume = 70,
  .useHeltec = true,
  .useCompass = true,
  .useNetGps = false,
  .useAis = false,
  .netGpsTcp = 0,
  .gpsPort = 10110,
  .gpsSource = 0,
  .alarmCpaNm = 0.1f,
  .alarmTcpaMin = 5,
  .webTiles = 1,
  .webSound = true,
  .lang = "it",
};
const float RADAR_RANGES[7] = {0.25f, 0.5f, 1.0f, 2.0f, 4.0f, 8.0f, 16.0f};
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static bool fromNvs = false;   // the flash had our settings (not erased by an installation)

#define SETTINGS_FILE "/sdcard/navigate/settings.txt"

// A copy of the settings on the microSD, one "key=value" per line: an installation that erases the flash
// (the "erase" choice of the flasher) does not lose them.
static void sd_write(const nav_settings_t* c) {
  if(!nav_snapshot().sdOk) return;
  FILE* f = fopen(SETTINGS_FILE, "w");
  if(!f) return;
  fprintf(f, "# Navigate Core Basic P4 settings (copy of the flash)\n");
  fprintf(f, "name=%s\nshare=%d\nrot=%d\naprof=%d\nrange=%d\nzoom=%d\nbright=%d\nup=%d\nslora=%d\nsais=%d\nrrange=%d\n",
          c->name, c->share, c->rotation, c->alarmProfile, c->alarmRangeNm, c->zoom, c->brightness, c->chartUp, c->showLora,
          c->showAis, c->radarRange);
  fprintf(f, "ssid=%s\npass=%s\naishost=%s\naisport=%u\nudpport=%u\ngpssrc=%d\n", c->wifiSsid, c->wifiPass, c->aisHost,
          c->aisPort, c->udpPort, c->gpsSource);
  fprintf(f, "gpshost=%s\ngpsport=%u\nuheltec=%d\nucompass=%d\nunetgps=%d\nuais=%d\nngtcp=%d\nsnd=%d\nvol=%d\n", c->gpsHost, c->gpsPort,
          c->useHeltec, c->useCompass, c->useNetGps, c->useAis, c->netGpsTcp, c->soundOn, c->volume);
  fprintf(f, "acpa=%d\natcpa=%d\nwtiles=%d\nwsound=%d\nlang=%s\n", (int)(c->alarmCpaNm * 100 + 0.5f), c->alarmTcpaMin, c->webTiles,
          c->webSound, c->lang);
  fclose(f);
}

static void str_set(char* dst, size_t n, const char* v) { strncpy(dst, v, n - 1); dst[n - 1] = '\0'; }

// After the microSD is mounted: if the flash had no settings, take them from the card
void settings_restore_sd(void) {
  if(fromNvs) { sd_write(&cur); return; }  // keep the card's copy up to date
  FILE* f = fopen(SETTINGS_FILE, "r");
  if(!f) return;
  nav_settings_t c = settings_get();
  char line[160];
  while(fgets(line, sizeof(line), f)) {
    char* eq = strchr(line, '=');
    if(line[0] == '#' || !eq) continue;
    *eq = '\0';
    char* v = eq + 1;
    v[strcspn(v, "\r\n")] = '\0';
    int n = atoi(v);
    if(!strcmp(line, "name")) str_set(c.name, sizeof(c.name), v);
    else if(!strcmp(line, "share")) c.share = n;
    else if(!strcmp(line, "rot") && n <= 2) c.rotation = n;
    else if(!strcmp(line, "aprof") && n <= 4) c.alarmProfile = n;
    else if(!strcmp(line, "range")) c.alarmRangeNm = n;
    else if(!strcmp(line, "zoom") && n >= 3 && n <= 18) c.zoom = n;
    else if(!strcmp(line, "bright") && n >= 10 && n <= 100) c.brightness = n;
    else if(!strcmp(line, "up") && n <= 2) c.chartUp = n;
    else if(!strcmp(line, "slora")) c.showLora = n;
    else if(!strcmp(line, "sais")) c.showAis = n;
    else if(!strcmp(line, "rrange") && n < 7) c.radarRange = n;
    else if(!strcmp(line, "ssid")) str_set(c.wifiSsid, sizeof(c.wifiSsid), v);
    else if(!strcmp(line, "pass")) str_set(c.wifiPass, sizeof(c.wifiPass), v);
    else if(!strcmp(line, "aishost")) str_set(c.aisHost, sizeof(c.aisHost), v);
    else if(!strcmp(line, "aisport")) c.aisPort = n;
    else if(!strcmp(line, "udpport")) c.udpPort = n;
    else if(!strcmp(line, "gpshost")) str_set(c.gpsHost, sizeof(c.gpsHost), v);
    else if(!strcmp(line, "gpsport")) c.gpsPort = n;
    else if(!strcmp(line, "uheltec")) c.useHeltec = n;
    else if(!strcmp(line, "snd")) c.soundOn = n;
    else if(!strcmp(line, "vol") && n >= 20 && n <= 100) c.volume = n;
    else if(!strcmp(line, "ucompass")) c.useCompass = n;
    else if(!strcmp(line, "unetgps")) c.useNetGps = n;
    else if(!strcmp(line, "uais")) c.useAis = n;
    else if(!strcmp(line, "ngtcp")) c.netGpsTcp = n ? 1 : 0;
    else if(!strcmp(line, "gpssrc") && n <= 2) c.gpsSource = n;
    else if(!strcmp(line, "acpa") && n >= 2 && n <= 500) c.alarmCpaNm = n / 100.0f;
    else if(!strcmp(line, "atcpa") && n >= 1 && n <= 60) c.alarmTcpaMin = n;
    else if(!strcmp(line, "wtiles") && n <= 2) c.webTiles = n;
    else if(!strcmp(line, "wsound")) c.webSound = n;
    else if(!strcmp(line, "lang")) str_set(c.lang, sizeof(c.lang), v);
  }
  fclose(f);
  settings_set(&c);  // back into the flash too
  ESP_LOGI("settings", "settings restored from the microSD");
}

void settings_load(void) {
  nvs_handle_t h;
  if(nvs_open("nav", NVS_READONLY, &h) != ESP_OK) return;
  fromNvs = true;
  nav_settings_t s = cur;
  size_t len = sizeof(s.name);
  nvs_get_str(h, "name", s.name, &len);
  uint8_t v;
  if(nvs_get_u8(h, "share", &v) == ESP_OK) s.share = v != 0;
  if(nvs_get_u8(h, "rot", &v) == ESP_OK && v <= 2) s.rotation = v;
  if(nvs_get_u8(h, "aprof", &v) == ESP_OK && v <= 4) s.alarmProfile = v;
  if(nvs_get_u8(h, "range", &v) == ESP_OK && (v == 0 || v == 3 || v == 6 || v == 12)) s.alarmRangeNm = v;
  if(nvs_get_u8(h, "zoom", &v) == ESP_OK && v >= 3 && v <= 18) s.zoom = v;
  if(nvs_get_u8(h, "bright", &v) == ESP_OK && v >= 10 && v <= 100) s.brightness = v;
  if(nvs_get_u8(h, "up", &v) == ESP_OK && v <= 2) s.chartUp = v;
  if(nvs_get_u8(h, "slora", &v) == ESP_OK) s.showLora = v;
  if(nvs_get_u8(h, "sais", &v) == ESP_OK) s.showAis = v;
  if(nvs_get_u8(h, "rrange", &v) == ESP_OK && v < 7) s.radarRange = v;
  if(nvs_get_u8(h, "gpssrc", &v) == ESP_OK && v <= 2) s.gpsSource = v;
  if(nvs_get_u8(h, "atcpa", &v) == ESP_OK && v >= 1 && v <= 60) s.alarmTcpaMin = v;
  if(nvs_get_u8(h, "wtiles", &v) == ESP_OK && v <= 2) s.webTiles = v;
  if(nvs_get_u8(h, "wsound", &v) == ESP_OK) s.webSound = v;
  uint16_t w;
  if(nvs_get_u16(h, "acpa", &w) == ESP_OK && w >= 2 && w <= 500) s.alarmCpaNm = w / 100.0f;
  len = sizeof(s.lang); nvs_get_str(h, "lang", s.lang, &len);
  if(nvs_get_u16(h, "aisport", &w) == ESP_OK) s.aisPort = w;
  if(nvs_get_u16(h, "udpport", &w) == ESP_OK) s.udpPort = w;
  if(nvs_get_u16(h, "gpsport", &w) == ESP_OK) s.gpsPort = w;
  if(nvs_get_u8(h, "uheltec", &v) == ESP_OK) s.useHeltec = v;
  if(nvs_get_u8(h, "snd", &v) == ESP_OK) s.soundOn = v;
  if(nvs_get_u8(h, "vol", &v) == ESP_OK && v >= 20 && v <= 100) s.volume = v;
  if(nvs_get_u8(h, "ucompass", &v) == ESP_OK) s.useCompass = v;
  if(nvs_get_u8(h, "unetgps", &v) == ESP_OK) s.useNetGps = v;
  else s.useNetGps = s.gpsSource == 2;  // from the earlier "GPS to use" choice
  if(nvs_get_u8(h, "uais", &v) == ESP_OK) s.useAis = v;
  if(nvs_get_u8(h, "ngtcp", &v) == ESP_OK) s.netGpsTcp = v ? 1 : 0;
  len = sizeof(s.gpsHost); nvs_get_str(h, "gpshost", s.gpsHost, &len);
  len = sizeof(s.wifiSsid); nvs_get_str(h, "ssid", s.wifiSsid, &len);
  len = sizeof(s.wifiPass); nvs_get_str(h, "pass", s.wifiPass, &len);
  len = sizeof(s.aisHost); nvs_get_str(h, "aishost", s.aisHost, &len);
  nvs_close(h);
  ESP_LOGI("settings", "WiFi \"%s\", password of %d characters", s.wifiSsid, (int)strlen(s.wifiPass));
  portENTER_CRITICAL(&mux);
  cur = s;
  portEXIT_CRITICAL(&mux);
}

float settings_alarm_cpa(const nav_settings_t* s) { return s->alarmProfile < 4 ? ALARM_CPA_NM[s->alarmProfile] : s->alarmCpaNm; }
float settings_alarm_tcpa_min(const nav_settings_t* s) { return s->alarmProfile < 4 ? ALARM_TCPA_MIN[s->alarmProfile] : s->alarmTcpaMin; }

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
  cur.wifiSsid[sizeof(cur.wifiSsid) - 1] = cur.wifiPass[sizeof(cur.wifiPass) - 1] = cur.aisHost[sizeof(cur.aisHost) - 1] = cur.gpsHost[sizeof(cur.gpsHost) - 1] = '\0';
  if(strcmp(cur.lang, "en")) strcpy(cur.lang, "it");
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
  nvs_set_u8(h, "slora", s->showLora);
  nvs_set_u8(h, "sais", s->showAis);
  nvs_set_u8(h, "rrange", s->radarRange);
  nvs_set_u8(h, "gpssrc", s->gpsSource);
  nvs_set_u16(h, "aisport", s->aisPort);
  nvs_set_u16(h, "udpport", s->udpPort);
  nvs_set_u16(h, "gpsport", s->gpsPort);
  nvs_set_u8(h, "uheltec", s->useHeltec);
  nvs_set_u8(h, "snd", s->soundOn);
  nvs_set_u8(h, "vol", s->volume);
  nvs_set_u8(h, "ucompass", s->useCompass);
  nvs_set_u8(h, "unetgps", s->useNetGps);
  nvs_set_u8(h, "uais", s->useAis);
  nvs_set_u8(h, "ngtcp", s->netGpsTcp);
  nvs_set_str(h, "gpshost", s->gpsHost);
  nvs_set_str(h, "ssid", s->wifiSsid);
  nvs_set_str(h, "pass", s->wifiPass);
  nvs_set_str(h, "aishost", s->aisHost);
  nvs_set_u8(h, "atcpa", s->alarmTcpaMin);
  nvs_set_u16(h, "acpa", (uint16_t)(s->alarmCpaNm * 100 + 0.5f));
  nvs_set_u8(h, "wtiles", s->webTiles);
  nvs_set_u8(h, "wsound", s->webSound);
  nvs_set_str(h, "lang", s->lang);
  esp_err_t e = nvs_commit(h);
  nvs_close(h);
  if(e != ESP_OK) ESP_LOGE("settings", "not saved in the flash: %s", esp_err_to_name(e));
  fromNvs = true;
  sd_write(s);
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

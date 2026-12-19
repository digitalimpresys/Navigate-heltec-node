// The Navigate Core Basic web app on the boat's network (http://<address of the P4>/): the same page as the
// Heltec node (web/index.html with the web/navplotter-*.js modules, embedded gzip-compressed at build time by
// p4/tools/embed_web.py), with the same /api/... calls answered from the P4's own state:
//   /api/state, /api/config (GET, POST), /api/userdata (waypoints and the rest of the page's data, on the
//   microSD), /api/track, /api/track.gpx, /api/track/new, /api/messages (GET, POST), /api/messages/read,
//   /api/mute, /api/quiet, /tiles/z/x/y.jpg (chart tiles from the microSD).
// Not here: /api/anchor (the page then keeps the anchor watch itself, as long as it is open), the dead
// reckoning and the black box download, the weather proxy (the page asks the weather service directly).
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nav.h"

static const char* TAG = "web";
static httpd_handle_t server = NULL;

extern const uint8_t page_gz_start[] asm("_binary_web_page_html_gz_start");
extern const uint8_t page_gz_end[] asm("_binary_web_page_html_gz_end");

#define USERDATA_FILE "/sdcard/navigate/userdata.json"
#define USERDATA_MAX 65536
#define FORM_MAX 2048

// ---------- a growing text buffer in PSRAM ----------
typedef struct { char* b; size_t n, cap; } sbuf_t;
static bool sb_init(sbuf_t* s, size_t cap) {
  s->b = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
  s->n = 0;
  s->cap = s->b ? cap : 0;
  if(s->b) s->b[0] = '\0';
  return s->b != NULL;
}
static void sb_printf(sbuf_t* s, const char* fmt, ...) {
  if(!s->b) return;
  for(int pass = 0; pass < 2; pass++) {
    va_list ap;
    va_start(ap, fmt);
    int k = vsnprintf(s->b + s->n, s->cap - s->n, fmt, ap);
    va_end(ap);
    if(k < 0) return;
    if(s->n + k < s->cap) { s->n += k; return; }
    size_t cap = (s->n + k + 1) * 2;
    char* nb = heap_caps_realloc(s->b, cap, MALLOC_CAP_SPIRAM);
    if(!nb) { s->b[s->n] = '\0'; return; }
    s->b = nb;
    s->cap = cap;
  }
}
// A JSON string, quotes included
static void sb_str(sbuf_t* s, const char* t) {
  sb_printf(s, "\"");
  for(; *t; t++) {
    unsigned char c = *t;
    if(c == '"' || c == '\\') sb_printf(s, "\\%c", c);
    else if(c >= 32 && c < 127) sb_printf(s, "%c", c);
  }
  sb_printf(s, "\"");
}
static esp_err_t send_json(httpd_req_t* req, sbuf_t* s) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t e = httpd_resp_send(req, s->b ? s->b : "{}", s->b ? s->n : 2);
  free(s->b);
  s->b = NULL;
  return e;
}
static esp_err_t send_text(httpd_req_t* req, const char* status, const char* json) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, json);
}
static const char* tf(bool b) { return b ? "true" : "false"; }

// ---------- form bodies (application/x-www-form-urlencoded) ----------
static void url_decode(char* s) {
  char* o = s;
  for(; *s; s++) {
    if(*s == '+') *o++ = ' ';
    else if(*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
      char h[3] = {s[1], s[2], 0};
      *o++ = (char)strtol(h, NULL, 16);
      s += 2;
    } else *o++ = *s;
  }
  *o = '\0';
}
// The whole body, '\0'-terminated; NULL if too long. To be freed.
static char* read_body(httpd_req_t* req, size_t max) {
  size_t len = req->content_len;
  if(len > max) return NULL;
  char* b = heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM);
  if(!b) return NULL;
  size_t got = 0;
  while(got < len) {
    int r = httpd_req_recv(req, b + got, len - got);
    if(r == HTTPD_SOCK_ERR_TIMEOUT) continue;
    if(r <= 0) { free(b); return NULL; }
    got += r;
  }
  b[len] = '\0';
  return b;
}
static bool form_get(const char* body, const char* key, char* out, size_t n) {
  if(!body || httpd_query_key_value(body, key, out, n) != ESP_OK) return false;
  url_decode(out);
  return true;
}
static bool query_get(httpd_req_t* req, const char* key, char* out, size_t n) {
  char q[160];
  if(httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
  return form_get(q, key, out, n);
}

// ---------- the page ----------
static esp_err_t page_get(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, (const char*)page_gz_start, page_gz_end - page_gz_start);
}

// ---------- /api/state ----------
static void track_state(sbuf_t* s) {
  uint32_t id = 0, total = 0, n = 0;
  if(bsp_display_lock(200)) {
    id = g_track.id;
    total = g_track.total;
    n = g_track.n;
    bsp_display_unlock();
  }
  sb_printf(s, "{\"id\":%lu,\"n\":%lu,\"first\":%lu}", (unsigned long)id, (unsigned long)total, (unsigned long)(total - n));
}

static esp_err_t state_get(httpd_req_t* req) {
  static target_t t[MAX_TARGETS];
  nav_state_t s = nav_snapshot();
  net_state_t ns = net_state();
  int64_t now = esp_timer_get_time();
  bool gpsOn = s.gpsLastUs && now - s.gpsLastUs < 10000000;
  bool moving = s.gpsFix && s.sog >= 0.5f;
  float hdg = nav_heading();
  sbuf_t b;
  if(!sb_init(&b, 24576)) return send_text(req, "500 Internal Server Error", "{}");
  sb_printf(&b,
            "{\"own\":{\"fix\":%s,\"lat\":%.7f,\"lon\":%.7f,\"sog\":%.2f,\"cog\":%.1f,\"cogValid\":%s,\"moving\":%s,\"sats\":%d,"
            "\"hdop\":%.1f,\"time\":\"%02d:%02d:%02d\"},\"targets\":[",
            tf(s.gpsFix), s.gpsFix ? s.lat : 0.0, s.gpsFix ? s.lon : 0.0, s.gpsFix ? s.sog : 0.0f, hdg,
            tf(s.gpsFix && (moving || (s.hdgValid && s.imuLastUs && now - s.imuLastUs < 5000000))), tf(moving), s.sats,
            s.hdop > 0 ? s.hdop : 99.9f, s.utcValid ? s.utcH : 0, s.utcValid ? s.utcM : 0, s.utcValid ? s.utcS : 0);
  int n = traffic_copy(t, MAX_TARGETS);
  const char* alarmName = NULL;
  for(int i = 0; i < n; i++) {
    char name[24];
    if(t[i].name[0]) snprintf(name, sizeof(name), "%s", t[i].name);
    else snprintf(name, sizeof(name), "%lu", (unsigned long)t[i].id);  // an AIS ship without its name yet: the MMSI
    bool alarm = t[i].alarm && !t[i].muted;
    if(alarm && !alarmName) alarmName = t[i].name[0] ? t[i].name : "AIS";
    sb_printf(&b, "%s{\"id\":\"%08lX\",\"name\":", i ? "," : "", (unsigned long)t[i].id);
    sb_str(&b, name);
    sb_printf(&b,
              ",\"type\":%u,\"sim\":%s,\"ais\":%s,\"lat\":%.7f,\"lon\":%.7f,\"sog\":%.2f,\"cog\":%.1f,\"age\":%lld,\"rssi\":%d,"
              "\"relayed\":%s,\"stale\":%s,\"dist\":%.3f,\"brg\":%.0f,\"cpaValid\":%s,\"cpa\":%.3f,\"tcpa\":%.0f,\"alarm\":%s}",
              t[i].type, tf(t[i].simulated), tf(t[i].ais), t[i].lat, t[i].lon, t[i].sog, t[i].cog, (long long)((now - t[i].lastUs) / 1000000),
              t[i].rssi, tf(t[i].relayed), tf(t[i].stale), t[i].distNm, t[i].brg, tf(t[i].cpaValid), t[i].cpaValid ? t[i].cpaNm : 0.0,
              t[i].cpaValid ? t[i].tcpaS : 0.0, tf(alarm));
  }
  sb_printf(&b, "],\"alarm\":%s,\"alarmName\":", tf(alarmName != NULL));
  sb_str(&b, alarmName ? alarmName : "");
  sb_printf(&b,
            ",\"lora\":{\"ok\":%s,\"tx\":%lu,\"rx\":%lu,\"relay\":%lu,\"freq\":%.3f},\"gpsBaud\":%d,\"sd\":%s,\"battery\":0,"
            "\"uptime\":%lld,\"sta\":%s,\"staIp\":\"%s\",\"apIp\":\"192.168.4.1\",\"msgStamp\":%lu,\"quiet\":[",
            tf(s.modemReady), (unsigned long)traffic_tx_count(), (unsigned long)s.rxPackets, (unsigned long)traffic_relay_count(),
            s.loraMhz > 0 ? s.loraMhz : 869.525f, gpsOn ? 115200 : 0, tf(s.sdOk), (long long)(now / 1000000), tf(ns.connected),
            ns.connected ? ns.ip : "", (unsigned long)chat_stamp());
  uint32_t q[16];
  int nq = traffic_quiet_list(q, 16);
  for(int i = 0; i < nq; i++) sb_printf(&b, "%s\"%08lX\"", i ? "," : "", (unsigned long)q[i]);
  sb_printf(&b, "],\"track\":");
  track_state(&b);
  sb_printf(&b, ",\"anchor\":null,\"dr\":null,\"log\":null,\"att\":");
  if(s.hdgValid && s.imuLastUs && now - s.imuLastUs < 5000000)
    sb_printf(&b, "{\"hdg\":%.1f,\"roll\":%.1f,\"pitch\":%.1f,\"acc\":%d,\"rot\":%.1f,\"src\":\"espnow\"}", s.hdg, s.roll, s.pitch,
              s.imuCal, s.rot);
  else sb_printf(&b, "null");
  sb_printf(&b, "}");
  return send_json(req, &b);
}

// ---------- /api/config ----------
static void config_json(sbuf_t* b, bool restartKey) {
  nav_settings_t c = settings_get();
  nav_state_t s = nav_snapshot();
  net_state_t ns = net_state();
  char name[NAV_NAME_LEN];
  settings_boat_name(name);
  sb_printf(b, "{\"name\":");
  sb_str(b, name);
  sb_printf(b,
            ",\"type\":0,\"share\":%s,\"alarmRange\":%u,\"lang\":\"%s\",\"tiles\":%u,\"sound\":%s,\"id\":\"%08lX\",\"version\":\"%s\","
            "\"msg\":true,\"alarmProfile\":%u,\"alarmCpa\":%.2f,\"alarmTcpa\":%u,\"trackShow\":true,"
            "\"apOnly\":true,\"scan\":false,\"net\":2,\"staSsid\":",
            tf(c.share), c.alarmRangeNm, c.lang, c.webTiles, tf(c.webSound), (unsigned long)s.modemId, NAV_VERSION, c.alarmProfile,
            c.alarmCpaNm, c.alarmTcpaMin);
  sb_str(b, c.wifiSsid);
  sb_printf(b, ",\"staPassSet\":%s,\"ssid\":\"\",\"host\":\"%s\"%s}", tf(c.wifiPass[0]), ns.connected ? ns.ip : "",
            restartKey ? ",\"restart\":false" : "");
}

static esp_err_t config_get(httpd_req_t* req) {
  sbuf_t b;
  if(!sb_init(&b, 1024)) return send_text(req, "500 Internal Server Error", "{}");
  config_json(&b, false);
  return send_json(req, &b);
}

static esp_err_t config_post(httpd_req_t* req) {
  char* body = read_body(req, FORM_MAX);
  if(!body) return send_text(req, "400 Bad Request", "{\"ok\":false}");
  nav_settings_t c = settings_get();
  char v[80];
  if(form_get(body, "name", v, sizeof(v))) {
    char clean[NAV_NAME_LEN];
    size_t k = 0;
    for(char* p = v; *p && k < NAV_NAME_LEN - 1; p++) if(*p >= ' ' && *p <= '~' && *p != '"' && *p != '\\') clean[k++] = *p;
    while(k && clean[k - 1] == ' ') k--;
    clean[k] = '\0';
    char* start = clean;
    while(*start == ' ') start++;
    if(*start) snprintf(c.name, sizeof(c.name), "%s", start);
  }
  if(form_get(body, "share", v, sizeof(v))) c.share = !strcmp(v, "1");
  if(form_get(body, "alarmRange", v, sizeof(v))) {
    int r = atoi(v);
    if(r == 0 || r == 3 || r == 6 || r == 12) c.alarmRangeNm = r;
  }
  if(form_get(body, "alarmProfile", v, sizeof(v))) {
    int p = atoi(v);
    if(p >= 0 && p <= 4) c.alarmProfile = p;
  }
  if(form_get(body, "alarmCpa", v, sizeof(v))) {
    float f = strtof(v, NULL);
    if(f >= 0.02f && f <= 5.0f) c.alarmCpaNm = f;
  }
  if(form_get(body, "alarmTcpa", v, sizeof(v))) {
    int m = atoi(v);
    if(m >= 1 && m <= 60) c.alarmTcpaMin = m;
  }
  if(form_get(body, "lang", v, sizeof(v))) strcpy(c.lang, !strcmp(v, "en") ? "en" : "it");
  if(form_get(body, "tiles", v, sizeof(v))) {
    int t = atoi(v);
    if(t >= 0 && t <= 2) c.webTiles = t;
  }
  if(form_get(body, "sound", v, sizeof(v))) c.webSound = !strcmp(v, "1");
  free(body);
  settings_set(&c);
  sbuf_t b;
  if(!sb_init(&b, 1024)) return send_text(req, "500 Internal Server Error", "{}");
  config_json(&b, true);
  return send_json(req, &b);
}

// ---------- /api/userdata: the page's waypoints and other data, one JSON document on the microSD ----------
static esp_err_t userdata_get(httpd_req_t* req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  FILE* f = nav_snapshot().sdOk ? fopen(USERDATA_FILE, "r") : NULL;
  if(!f) return httpd_resp_sendstr(req, "{}");
  char* buf = heap_caps_malloc(4096, MALLOC_CAP_SPIRAM);
  size_t r;
  while(buf && (r = fread(buf, 1, 4096, f)) > 0) {
    if(httpd_resp_send_chunk(req, buf, r) != ESP_OK) break;
  }
  fclose(f);
  free(buf);
  return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t userdata_post(httpd_req_t* req) {
  if(!nav_snapshot().sdOk) return send_text(req, "500 Internal Server Error", "{\"ok\":false}");
  char* body = read_body(req, USERDATA_MAX);
  if(!body || body[0] != '{') { free(body); return send_text(req, "400 Bad Request", "{\"ok\":false}"); }
  mkdir("/sdcard/navigate", 0777);
  FILE* f = fopen(USERDATA_FILE ".tmp", "w");
  size_t len = strlen(body);
  bool ok = f && fwrite(body, 1, len, f) == len;
  if(f) fclose(f);
  free(body);
  if(ok) {
    remove(USERDATA_FILE);
    ok = rename(USERDATA_FILE ".tmp", USERDATA_FILE) == 0;
  }
  return ok ? send_text(req, "200 OK", "{\"ok\":true}") : send_text(req, "500 Internal Server Error", "{\"ok\":false}");
}

// ---------- the track ----------
// A copy of the points (taken in the LVGL task's lock), from index "from" on
static int track_copy(uint32_t from, track_pt_t** out, uint32_t* id, uint32_t* first) {
  *out = NULL;
  int count = 0;
  if(!bsp_display_lock(500)) return -1;
  *id = g_track.id;
  *first = g_track.total - g_track.n;
  if(from < *first) from = *first;
  int skip = from - *first;
  count = g_track.n - skip;
  if(count > 0 && g_track.p) {
    *out = heap_caps_malloc(count * sizeof(track_pt_t), MALLOC_CAP_SPIRAM);
    if(*out) {
      int start = (g_track.head - g_track.n + TRACK_MAX) % TRACK_MAX;
      for(int i = 0; i < count; i++) (*out)[i] = g_track.p[(start + skip + i) % TRACK_MAX];
    } else count = 0;
  } else count = 0;
  bsp_display_unlock();
  return count;
}

static esp_err_t track_get(httpd_req_t* req) {
  char v[16];
  uint32_t from = query_get(req, "from", v, sizeof(v)) ? strtoul(v, NULL, 10) : 0;
  track_pt_t* p;
  uint32_t id, first;
  int n = track_copy(from, &p, &id, &first);
  if(n < 0) return send_text(req, "503 Service Unavailable", "{}");
  if(from < first) from = first;
  sbuf_t b;
  if(!sb_init(&b, 64 + n * 28)) { free(p); return send_text(req, "500 Internal Server Error", "{}"); }
  sb_printf(&b, "{\"id\":%lu,\"first\":%lu,\"from\":%lu,\"points\":[", (unsigned long)id, (unsigned long)first, (unsigned long)from);
  for(int i = 0; i < n; i++) sb_printf(&b, "%s[%ld,%ld,0]", i ? "," : "", lroundf(p[i].lat * 1e6f), lroundf(p[i].lon * 1e6f));
  sb_printf(&b, "]}");
  free(p);
  return send_json(req, &b);
}

static esp_err_t track_gpx(httpd_req_t* req) {
  track_pt_t* p;
  uint32_t id, first;
  int n = track_copy(0, &p, &id, &first);
  if(n < 0) return send_text(req, "503 Service Unavailable", "{}");
  char name[NAV_NAME_LEN], hdr[80];
  settings_boat_name(name);
  snprintf(hdr, sizeof(hdr), "attachment; filename=\"navigate-track-%lu.gpx\"", (unsigned long)id);
  httpd_resp_set_type(req, "application/gpx+xml");
  httpd_resp_set_hdr(req, "Content-Disposition", hdr);
  sbuf_t b;
  if(!sb_init(&b, 256 + n * 48)) { free(p); return send_text(req, "500 Internal Server Error", "{}"); }
  sb_printf(&b, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"Navigate\" "
                "xmlns=\"http://www.topografix.com/GPX/1/1\">\n<trk><name>");
  for(const char* c = name; *c; c++) if(*c != '<' && *c != '>' && *c != '&') sb_printf(&b, "%c", *c);
  sb_printf(&b, "</name><trkseg>\n");
  for(int i = 0; i < n; i++) sb_printf(&b, "<trkpt lat=\"%.6f\" lon=\"%.6f\"/>\n", p[i].lat, p[i].lon);
  sb_printf(&b, "</trkseg></trk>\n</gpx>\n");
  free(p);
  esp_err_t e = httpd_resp_send(req, b.b, b.n);
  free(b.b);
  return e;
}

static esp_err_t track_new(httpd_req_t* req) {
  if(bsp_display_lock(500)) {
    track_clear();
    bsp_display_unlock();
  }
  return send_text(req, "200 OK", "{\"ok\":true}");
}

// ---------- alarms ----------
static esp_err_t mute_post(httpd_req_t* req) {
  char* body = read_body(req, FORM_MAX);
  char v[8] = "1";
  form_get(body, "on", v, sizeof(v));
  free(body);
  if(strcmp(v, "0")) traffic_mute_alarms();
  else traffic_unmute_all();
  return send_text(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t quiet_post(httpd_req_t* req) {
  char* body = read_body(req, FORM_MAX);
  char id[16] = "", on[8] = "";
  form_get(body, "id", id, sizeof(id));
  form_get(body, "on", on, sizeof(on));
  free(body);
  traffic_set_quiet(strtoul(id, NULL, 16), !strcmp(on, "1"));
  return send_text(req, "200 OK", "{\"ok\":true}");
}

// ---------- messages ----------
static esp_err_t messages_get(httpd_req_t* req) {
  static chat_msg_t m[64];
  int n = chat_copy(m, 64);
  int64_t now = esp_timer_get_time();
  sbuf_t b;
  if(!sb_init(&b, 2048 + n * 160)) return send_text(req, "500 Internal Server Error", "{}");
  sb_printf(&b, "{\"stamp\":%lu,\"messages\":[", (unsigned long)chat_stamp());
  for(int i = 0; i < n; i++) {
    sb_printf(&b, "%s{\"mine\":%s,\"all\":%s,\"peer\":\"%08lX\",\"status\":%u,\"unread\":%s,\"age\":%lld,\"name\":", i ? "," : "",
              tf(m[i].mine), tf(m[i].toAll), (unsigned long)m[i].peer, m[i].status, tf(m[i].unread), (long long)((now - m[i].us) / 1000000));
    sb_str(&b, m[i].peerName);
    sb_printf(&b, ",\"text\":");
    sb_str(&b, m[i].text);
    sb_printf(&b, "}");
  }
  sb_printf(&b, "]}");
  return send_json(req, &b);
}

static esp_err_t messages_post(httpd_req_t* req) {
  char* body = read_body(req, FORM_MAX);
  char text[MSG_TEXT_LEN * 3] = "", to[16] = "", name[40] = "";
  form_get(body, "text", text, sizeof(text));
  form_get(body, "to", to, sizeof(to));
  form_get(body, "name", name, sizeof(name));
  free(body);
  // only plain printable characters go over LoRa
  size_t k = 0;
  for(char* p = text; *p; p++) if(*p >= ' ' && *p <= '~') text[k++] = *p;
  text[k] = '\0';
  while(k && text[k - 1] == ' ') text[--k] = '\0';
  if(k == 0 || k >= MSG_TEXT_LEN) return send_text(req, "400 Bad Request", "{\"ok\":false}");
  uint32_t id = strtoul(to, NULL, 16);
  char peerName[NAV_NAME_LEN];
  strncpy(peerName, name, sizeof(peerName) - 1);
  peerName[sizeof(peerName) - 1] = 0;
  static target_t t[MAX_TARGETS];
  int n = traffic_copy(t, MAX_TARGETS);
  for(int i = 0; i < n; i++) if(t[i].id == id && !t[i].ais) memcpy(peerName, t[i].name, sizeof(peerName));
  chat_send(id, peerName, text);
  return send_text(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t messages_read(httpd_req_t* req) {
  char* body = read_body(req, FORM_MAX);
  char peer[16] = "", all[8];
  bool isAll = form_get(body, "all", all, sizeof(all));
  form_get(body, "peer", peer, sizeof(peer));
  free(body);
  chat_mark_read(strtoul(peer, NULL, 16), isAll);
  return send_text(req, "200 OK", "{\"ok\":true}");
}

// ---------- chart tiles from the microSD ----------
static esp_err_t tile_get(httpd_req_t* req) {
  const char* uri = req->uri;
  size_t len = strcspn(uri, "?");
  if(len > 48 || strstr(uri, "..") || len < 12 || strncmp(uri + len - 4, ".jpg", 4)) {
    httpd_resp_send_404(req);
    return ESP_OK;
  }
  char path[64];
  snprintf(path, sizeof(path), "/sdcard%.*s", (int)len, uri);
  FILE* f = fopen(path, "rb");
  if(!f) {
    httpd_resp_send_404(req);
    return ESP_OK;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "max-age=86400");
  char* buf = heap_caps_malloc(8192, MALLOC_CAP_SPIRAM);
  size_t r;
  while(buf && (r = fread(buf, 1, 8192, f)) > 0) {
    if(httpd_resp_send_chunk(req, buf, r) != ESP_OK) break;
  }
  fclose(f);
  free(buf);
  return httpd_resp_send_chunk(req, NULL, 0);
}

void web_start(void) {
  if(server) return;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.stack_size = 10240;
  cfg.max_uri_handlers = 20;
  cfg.max_open_sockets = 7;
  cfg.lru_purge_enable = true;
  cfg.uri_match_fn = httpd_uri_match_wildcard;
  if(httpd_start(&server, &cfg) != ESP_OK) {
    ESP_LOGE(TAG, "web server did not start");
    return;
  }
  const httpd_uri_t uris[] = {
      {.uri = "/", .method = HTTP_GET, .handler = page_get},
      {.uri = "/index.html", .method = HTTP_GET, .handler = page_get},
      {.uri = "/api/state", .method = HTTP_GET, .handler = state_get},
      {.uri = "/api/config", .method = HTTP_GET, .handler = config_get},
      {.uri = "/api/config", .method = HTTP_POST, .handler = config_post},
      {.uri = "/api/userdata", .method = HTTP_GET, .handler = userdata_get},
      {.uri = "/api/userdata", .method = HTTP_POST, .handler = userdata_post},
      {.uri = "/api/track", .method = HTTP_GET, .handler = track_get},
      {.uri = "/api/track.gpx", .method = HTTP_GET, .handler = track_gpx},
      {.uri = "/api/track/new", .method = HTTP_POST, .handler = track_new},
      {.uri = "/api/mute", .method = HTTP_POST, .handler = mute_post},
      {.uri = "/api/quiet", .method = HTTP_POST, .handler = quiet_post},
      {.uri = "/api/messages", .method = HTTP_GET, .handler = messages_get},
      {.uri = "/api/messages", .method = HTTP_POST, .handler = messages_post},
      {.uri = "/api/messages/read", .method = HTTP_POST, .handler = messages_read},
      {.uri = "/tiles/*", .method = HTTP_GET, .handler = tile_get},
  };
  for(size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) httpd_register_uri_handler(server, &uris[i]);
  ESP_LOGI(TAG, "web app on port 80 (%u bytes)", (unsigned)(page_gz_end - page_gz_start));
}

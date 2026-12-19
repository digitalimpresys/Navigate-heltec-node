// Waypoints and routes, the same as the web app: named waypoints, a destination, named routes made of waypoints;
// following a route moves the destination from waypoint to waypoint. One JSON document on the microSD
// (/sdcard/navigate/userdata.json), the very one the web app reads and writes through /api/userdata, so the screen
// and the phone show and change the same waypoints. "version" goes up at every change: the web app reloads.
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nav.h"

#define PLAN_FILE "/sdcard/navigate/userdata.json"
#define LEGACY_ROUTE "/sdcard/navigate/route.txt"
#define ARRIVAL_NM 0.05

static const char* TAG = "plan";
plan_t g_plan;
static SemaphoreHandle_t mtx;

void plan_lock(void) { if(mtx) xSemaphoreTakeRecursive(mtx, portMAX_DELAY); }
void plan_unlock(void) { if(mtx) xSemaphoreGiveRecursive(mtx); }

wp_t* plan_wp(int id) {
  for(int i = 0; i < g_plan.nWps; i++) if(g_plan.wps[i].id == id) return &g_plan.wps[i];
  return NULL;
}
rt_t* plan_rt(int id) {
  for(int i = 0; i < g_plan.nRoutes; i++) if(g_plan.routes[i].id == id) return &g_plan.routes[i];
  return NULL;
}

// ---------- JSON out ----------
static void put_str(char** o, char* end, const char* s) {
  char* p = *o;
  if(p < end) *p++ = '"';
  for(; *s && p < end - 7; s++) {
    unsigned char c = *s;
    if(c == '"' || c == '\\') { *p++ = '\\'; *p++ = c; }
    else if(c < 32) *p++ = ' ';
    else *p++ = c;
  }
  if(p < end) *p++ = '"';
  *o = p;
}
#define PUT(...) do { int k_ = snprintf(o, end - o, __VA_ARGS__); if(k_ > 0) o += k_ < end - o ? k_ : end - o - 1; } while(0)

int plan_json(char* buf, size_t n) {
  char *o = buf, *end = buf + n - 1;
  plan_lock();
  PUT("{\"wps\":[");
  for(int i = 0; i < g_plan.nWps; i++) {
    const wp_t* w = &g_plan.wps[i];
    PUT("%s{\"id\":%d,\"name\":", i ? "," : "", w->id);
    put_str(&o, end, w->name);
    PUT(",\"lat\":%.7f,\"lon\":%.7f}", w->lat, w->lon);
  }
  PUT("],\"dest\":");
  if(g_plan.dest) PUT("%d", g_plan.dest); else PUT("null");
  PUT(",\"nextId\":%d,\"routes\":[", g_plan.nextId);
  for(int i = 0; i < g_plan.nRoutes; i++) {
    const rt_t* r = &g_plan.routes[i];
    PUT("%s{\"id\":%d,\"name\":", i ? "," : "", r->id);
    put_str(&o, end, r->name);
    PUT(",\"wps\":[");
    for(int k = 0; k < r->n; k++) PUT("%s%d", k ? "," : "", r->wps[k]);
    PUT("]}");
  }
  PUT("],\"route\":");
  if(g_plan.route) PUT("%d", g_plan.route); else PUT("null");
  PUT(",\"nextRouteId\":%d,\"version\":%lu}", g_plan.nextRouteId, (unsigned long)g_plan.version);
  plan_unlock();
  *o = '\0';
  return o - buf;
}

// ---------- JSON in: a small reader for the web app's document ----------
typedef struct { const char* p; bool err; } rd_t;
static void ws(rd_t* r) { while(*r->p && isspace((unsigned char)*r->p)) r->p++; }
static bool eat(rd_t* r, char c) { ws(r); if(*r->p == c) { r->p++; return true; } return false; }
static void rd_string(rd_t* r, char* out, size_t n) {
  size_t k = 0;
  ws(r);
  if(*r->p != '"') { r->err = true; return; }
  r->p++;
  while(*r->p && *r->p != '"') {
    unsigned c = (unsigned char)*r->p++;
    if(c == '\\') {
      char e = *r->p++;
      if(e == 'u') {
        unsigned u = 0;
        for(int i = 0; i < 4 && isxdigit((unsigned char)*r->p); i++, r->p++) u = u * 16 + (isdigit((unsigned char)*r->p) ? *r->p - '0' : (tolower(*r->p) - 'a' + 10));
        // to UTF-8 (the basic plane is enough for names)
        if(u < 0x80) { if(k + 1 < n) out[k++] = u; }
        else if(u < 0x800) { if(k + 2 < n) { out[k++] = 0xC0 | (u >> 6); out[k++] = 0x80 | (u & 0x3F); } }
        else if(k + 3 < n) { out[k++] = 0xE0 | (u >> 12); out[k++] = 0x80 | ((u >> 6) & 0x3F); out[k++] = 0x80 | (u & 0x3F); }
        continue;
      }
      c = e == 'n' || e == 't' || e == 'r' ? ' ' : e;
    }
    if(k + 1 < n) out[k++] = c;
  }
  if(*r->p == '"') r->p++; else r->err = true;
  if(n) out[k < n ? k : n - 1] = '\0';
}
static double rd_number(rd_t* r, bool* isNull) {
  ws(r);
  if(isNull) *isNull = false;
  if(!strncmp(r->p, "null", 4)) { r->p += 4; if(isNull) *isNull = true; return 0; }
  char* e;
  double v = strtod(r->p, &e);
  if(e == r->p) { r->err = true; return 0; }
  r->p = e;
  return v;
}
static void rd_skip(rd_t* r);
static void rd_skip_container(rd_t* r, char open, char close) {
  r->p++;
  int depth = 1;
  while(*r->p && depth) {
    if(*r->p == '"') { char tmp[2]; rd_string(r, tmp, 1); continue; }
    if(*r->p == open) depth++;
    else if(*r->p == close) depth--;
    r->p++;
  }
}
static void rd_skip(rd_t* r) {
  ws(r);
  if(*r->p == '"') { char tmp[2]; rd_string(r, tmp, 1); }
  else if(*r->p == '{') rd_skip_container(r, '{', '}');
  else if(*r->p == '[') rd_skip_container(r, '[', ']');
  else if(!strncmp(r->p, "true", 4)) r->p += 4;
  else if(!strncmp(r->p, "false", 5)) r->p += 5;
  else rd_number(r, NULL);
}

static void rd_wp(rd_t* r, wp_t* w) {
  memset(w, 0, sizeof(*w));
  if(!eat(r, '{')) { r->err = true; return; }
  if(eat(r, '}')) return;
  do {
    char key[16];
    rd_string(r, key, sizeof(key));
    if(!eat(r, ':')) { r->err = true; return; }
    if(!strcmp(key, "id")) w->id = (int)rd_number(r, NULL);
    else if(!strcmp(key, "name")) rd_string(r, w->name, sizeof(w->name));
    else if(!strcmp(key, "lat")) w->lat = rd_number(r, NULL);
    else if(!strcmp(key, "lon")) w->lon = rd_number(r, NULL);
    else rd_skip(r);
  } while(!r->err && eat(r, ','));
  if(!eat(r, '}')) r->err = true;
}
static void rd_rt(rd_t* r, rt_t* t) {
  memset(t, 0, sizeof(*t));
  if(!eat(r, '{')) { r->err = true; return; }
  if(eat(r, '}')) return;
  do {
    char key[16];
    rd_string(r, key, sizeof(key));
    if(!eat(r, ':')) { r->err = true; return; }
    if(!strcmp(key, "id")) t->id = (int)rd_number(r, NULL);
    else if(!strcmp(key, "name")) rd_string(r, t->name, sizeof(t->name));
    else if(!strcmp(key, "wps")) {
      if(!eat(r, '[')) { r->err = true; return; }
      if(!eat(r, ']')) {
        do {
          int id = (int)rd_number(r, NULL);
          if(t->n < RT_WPS) t->wps[t->n++] = id;
        } while(!r->err && eat(r, ','));
        if(!eat(r, ']')) r->err = true;
      }
    } else rd_skip(r);
  } while(!r->err && eat(r, ','));
  if(!eat(r, '}')) r->err = true;
}

// Reads a document into *out; false if it does not look like the web app's
static bool parse(const char* text, plan_t* out) {
  rd_t r = {text, false};
  memset(out, 0, sizeof(*out));
  out->nextId = 1;
  out->nextRouteId = 1;
  bool haveWps = false;
  if(!eat(&r, '{')) return false;
  if(eat(&r, '}')) return false;
  do {
    char key[20];
    rd_string(&r, key, sizeof(key));
    if(!eat(&r, ':')) return false;
    bool nul;
    if(!strcmp(key, "wps")) {
      haveWps = true;
      if(!eat(&r, '[')) return false;
      if(!eat(&r, ']')) {
        do {
          wp_t w;
          rd_wp(&r, &w);
          if(!r.err && w.id > 0 && out->nWps < WP_MAX) out->wps[out->nWps++] = w;
        } while(!r.err && eat(&r, ','));
        if(!eat(&r, ']')) return false;
      }
    } else if(!strcmp(key, "routes")) {
      if(!eat(&r, '[')) return false;
      if(!eat(&r, ']')) {
        do {
          rt_t t;
          rd_rt(&r, &t);
          if(!r.err && t.id > 0 && out->nRoutes < RT_MAX) out->routes[out->nRoutes++] = t;
        } while(!r.err && eat(&r, ','));
        if(!eat(&r, ']')) return false;
      }
    } else if(!strcmp(key, "dest")) { int v = (int)rd_number(&r, &nul); out->dest = nul ? 0 : v; }
    else if(!strcmp(key, "route")) { int v = (int)rd_number(&r, &nul); out->route = nul ? 0 : v; }
    else if(!strcmp(key, "nextId")) out->nextId = (int)rd_number(&r, NULL);
    else if(!strcmp(key, "nextRouteId")) out->nextRouteId = (int)rd_number(&r, NULL);
    else if(!strcmp(key, "version")) rd_number(&r, NULL);
    else rd_skip(&r);
    if(r.err) return false;
  } while(eat(&r, ','));
  if(!eat(&r, '}') || !haveWps) return false;
  // Tidy: ids that exist, counters past the ids in use
  for(int i = 0; i < out->nWps; i++) if(out->wps[i].id >= out->nextId) out->nextId = out->wps[i].id + 1;
  for(int i = 0; i < out->nRoutes; i++) if(out->routes[i].id >= out->nextRouteId) out->nextRouteId = out->routes[i].id + 1;
  return true;
}

// ---------- the card ----------
static void save_locked(void) {
  if(!nav_snapshot().sdOk) return;
  char* buf = heap_caps_malloc(PLAN_JSON_MAX, MALLOC_CAP_SPIRAM);
  if(!buf) return;
  int n = plan_json(buf, PLAN_JSON_MAX);
  mkdir("/sdcard/navigate", 0777);
  FILE* f = fopen(PLAN_FILE ".tmp", "w");
  bool ok = f && fwrite(buf, 1, n, f) == (size_t)n;
  if(f) fclose(f);
  free(buf);
  if(ok) {
    remove(PLAN_FILE);
    rename(PLAN_FILE ".tmp", PLAN_FILE);
  } else {
    ESP_LOGW(TAG, "not saved on the microSD");
  }
}

void plan_changed(void) {
  plan_lock();
  // a destination or route that no longer exists is dropped
  if(g_plan.dest && !plan_wp(g_plan.dest)) g_plan.dest = 0;
  if(g_plan.route && !plan_rt(g_plan.route)) g_plan.route = 0;
  g_plan.version++;
  save_locked();
  plan_unlock();
}

bool plan_set_json(const char* text) {
  static plan_t tmp;
  plan_lock();
  bool ok = parse(text, &tmp);
  if(ok) {
    uint32_t v = g_plan.version;
    g_plan = tmp;
    g_plan.version = v;
    plan_changed();
  }
  plan_unlock();
  return ok;
}

// The route drawn with the earlier versions (route.txt, "lat,lon" per line): waypoints WP1.. and "Rotta 1"
static void legacy_route(void) {
  FILE* f = fopen(LEGACY_ROUTE, "r");
  if(!f) return;
  char line[80];
  double la, lo;
  rt_t* r = &g_plan.routes[0];
  memset(r, 0, sizeof(*r));
  while(fgets(line, sizeof(line), f) && g_plan.nWps < WP_MAX) {
    if(sscanf(line, "%lf,%lf", &la, &lo) != 2) continue;
    wp_t* w = &g_plan.wps[g_plan.nWps++];
    w->id = g_plan.nextId++;
    snprintf(w->name, sizeof(w->name), "WP%d", w->id);
    w->lat = la;
    w->lon = lo;
    if(r->n < RT_WPS) r->wps[r->n++] = w->id;
  }
  fclose(f);
  if(r->n) {
    r->id = g_plan.nextRouteId++;
    snprintf(r->name, sizeof(r->name), "Rotta %d", r->id);
    g_plan.nRoutes = 1;
  }
  ESP_LOGI(TAG, "%d waypoints taken from the old route", g_plan.nWps);
  rename(LEGACY_ROUTE, LEGACY_ROUTE ".old");
}

void plan_init(void) {
  mtx = xSemaphoreCreateRecursiveMutex();
  memset(&g_plan, 0, sizeof(g_plan));
  g_plan.nextId = 1;
  g_plan.nextRouteId = 1;
  g_plan.version = (uint32_t)(esp_random() & 0xFFFF) + 1;  // a new number after a start: the web app reloads
  FILE* f = fopen(PLAN_FILE, "r");
  if(f) {
    char* buf = heap_caps_calloc(1, PLAN_JSON_MAX, MALLOC_CAP_SPIRAM);
    if(buf) {
      fread(buf, 1, PLAN_JSON_MAX - 1, f);
      static plan_t tmp;
      if(parse(buf, &tmp)) {
        uint32_t v = g_plan.version;
        g_plan = tmp;
        g_plan.version = v;
      } else {
        ESP_LOGW(TAG, "%s not readable", PLAN_FILE);
      }
      free(buf);
    }
    fclose(f);
  } else {
    legacy_route();
    if(g_plan.nWps) save_locked();
  }
  ESP_LOGI(TAG, "%d waypoints, %d routes", g_plan.nWps, g_plan.nRoutes);
}

// ---------- changes, as the web app's buttons ----------
int plan_add_wp(const char* name, double lat, double lon) {
  plan_lock();
  int id = 0;
  if(g_plan.nWps < WP_MAX) {
    wp_t* w = &g_plan.wps[g_plan.nWps++];
    w->id = id = g_plan.nextId++;
    if(name && *name) snprintf(w->name, sizeof(w->name), "%s", name);
    else snprintf(w->name, sizeof(w->name), "WP%d", w->id);
    w->lat = lat;
    w->lon = lon;
    plan_changed();
  }
  plan_unlock();
  return id;
}

void plan_delete_wp(int id) {
  plan_lock();
  for(int i = 0; i < g_plan.nWps; i++) {
    if(g_plan.wps[i].id != id) continue;
    memmove(&g_plan.wps[i], &g_plan.wps[i + 1], (g_plan.nWps - i - 1) * sizeof(wp_t));
    g_plan.nWps--;
    break;
  }
  for(int i = 0; i < g_plan.nRoutes; i++) {
    rt_t* r = &g_plan.routes[i];
    int k = 0;
    for(int j = 0; j < r->n; j++) if(r->wps[j] != id) r->wps[k++] = r->wps[j];
    r->n = k;
  }
  if(g_plan.dest == id) g_plan.dest = 0;
  plan_changed();
  plan_unlock();
}

static bool route_has(const rt_t* r, int id) {
  for(int i = 0; i < r->n; i++) if(r->wps[i] == id) return true;
  return false;
}

void plan_go(int id) {
  plan_lock();
  g_plan.dest = g_plan.dest == id ? 0 : id;
  rt_t* r = plan_rt(g_plan.route);
  if(r && (!g_plan.dest || !route_has(r, g_plan.dest))) g_plan.route = 0;
  plan_changed();
  plan_unlock();
}

void plan_follow(int id) {
  plan_lock();
  if(g_plan.route == id) { g_plan.route = 0; g_plan.dest = 0; }
  else {
    rt_t* r = plan_rt(id);
    int first = 0;
    for(int i = 0; r && i < r->n && !first; i++) if(plan_wp(r->wps[i])) first = r->wps[i];
    if(first) { g_plan.route = id; g_plan.dest = first; }
  }
  plan_changed();
  plan_unlock();
}

int plan_new_route(const char* name) {
  plan_lock();
  int id = 0;
  if(g_plan.nRoutes < RT_MAX) {
    rt_t* r = &g_plan.routes[g_plan.nRoutes++];
    memset(r, 0, sizeof(*r));
    r->id = id = g_plan.nextRouteId++;
    if(name && *name) snprintf(r->name, sizeof(r->name), "%s", name);
    else snprintf(r->name, sizeof(r->name), "Rotta %d", r->id);
    plan_changed();
  }
  plan_unlock();
  return id;
}

void plan_delete_route(int id) {
  plan_lock();
  for(int i = 0; i < g_plan.nRoutes; i++) {
    if(g_plan.routes[i].id != id) continue;
    memmove(&g_plan.routes[i], &g_plan.routes[i + 1], (g_plan.nRoutes - i - 1) * sizeof(rt_t));
    g_plan.nRoutes--;
    break;
  }
  if(g_plan.route == id) { g_plan.route = 0; g_plan.dest = 0; }
  plan_changed();
  plan_unlock();
}

// Route editing: add a waypoint at the end, remove the leg i, move it by d
void plan_route_add(int rid, int wp) {
  plan_lock();
  rt_t* r = plan_rt(rid);
  if(r && r->n < RT_WPS) { r->wps[r->n++] = wp; plan_changed(); }
  plan_unlock();
}
void plan_route_remove(int rid, int i) {
  plan_lock();
  rt_t* r = plan_rt(rid);
  if(r && i >= 0 && i < r->n) { memmove(&r->wps[i], &r->wps[i + 1], (r->n - i - 1) * sizeof(r->wps[0])); r->n--; plan_changed(); }
  plan_unlock();
}
void plan_route_move(int rid, int i, int d) {
  plan_lock();
  rt_t* r = plan_rt(rid);
  int j = i + d;
  if(r && i >= 0 && i < r->n && j >= 0 && j < r->n) {
    int t = r->wps[i]; r->wps[i] = r->wps[j]; r->wps[j] = t;
    plan_changed();
  }
  plan_unlock();
}

void plan_rename_wp(int id, const char* name) {
  plan_lock();
  wp_t* w = plan_wp(id);
  if(w && name && *name) { snprintf(w->name, sizeof(w->name), "%s", name); plan_changed(); }
  plan_unlock();
}
void plan_rename_route(int id, const char* name) {
  plan_lock();
  rt_t* r = plan_rt(id);
  if(r && name && *name) { snprintf(r->name, sizeof(r->name), "%s", name); plan_changed(); }
  plan_unlock();
}

double plan_route_nm(const rt_t* r, int from) {
  double nm = 0;
  const wp_t* prev = NULL;
  for(int i = from < 0 ? 0 : from; i < r->n; i++) {
    const wp_t* w = plan_wp(r->wps[i]);
    if(!w) continue;
    if(prev) nm += nav_dist_nm(prev->lat, prev->lon, w->lat, w->lon);
    prev = w;
  }
  return nm;
}

// Once a second: on a followed route, the next waypoint when this one is reached
void plan_tick(void) {
  nav_state_t s = nav_snapshot();
  if(!s.gpsFix) return;
  plan_lock();
  rt_t* r = plan_rt(g_plan.route);
  wp_t* d = plan_wp(g_plan.dest);
  if(r && d && nav_dist_nm(s.lat, s.lon, d->lat, d->lon) <= ARRIVAL_NM) {
    for(int i = 0; i < r->n; i++) {
      if(r->wps[i] != g_plan.dest) continue;
      for(int k = i + 1; k < r->n; k++) {
        if(plan_wp(r->wps[k])) {
          g_plan.dest = r->wps[k];
          ESP_LOGI(TAG, "waypoint reached, next %s", plan_wp(g_plan.dest)->name);
          plan_changed();
          break;
        }
      }
      break;
    }
  }
  plan_unlock();
}

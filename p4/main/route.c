// Plotting: one route of waypoints, the track of our boat, and the man overboard point.
// Everything here runs in the LVGL task (screen events and its once-a-second timer): no locking.
// The route is kept on the microSD (/sdcard/navigate/route.txt, "lat,lon" per line); the track goes to
// /sdcard/navigate/track.csv as well as into memory for drawing.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nav.h"

#define ROUTE_FILE "/sdcard/navigate/route.txt"
#define TRACK_FILE "/sdcard/navigate/track.csv"
#define TRACK_MIN_M 15.0      // a new track point after this distance...
#define TRACK_MAX_S 60        // ...or this time while moving
#define ARRIVE_NM 0.05        // a waypoint is reached within this distance

static const char* TAG = "route";

route_t g_route;
track_t g_track;
mob_t g_mob;

double nav_dist_nm(double lat1, double lon1, double lat2, double lon2) {
  double r = M_PI / 180.0, dlat = (lat2 - lat1) * r, dlon = (lon2 - lon1) * r;
  double a = sin(dlat / 2) * sin(dlat / 2) + cos(lat1 * r) * cos(lat2 * r) * sin(dlon / 2) * sin(dlon / 2);
  return 2 * atan2(sqrt(a), sqrt(1 - a)) * 3440.065;
}

double nav_bearing(double lat1, double lon1, double lat2, double lon2) {
  double r = M_PI / 180.0, p1 = lat1 * r, p2 = lat2 * r, dl = (lon2 - lon1) * r;
  double b = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) / r;
  return fmod(b + 360.0, 360.0);
}

void route_save(void) {
  nav_state_t s = nav_snapshot();
  if(!s.sdOk) return;
  FILE* f = fopen(ROUTE_FILE, "w");
  if(!f) return;
  fprintf(f, "# Navigate route: lat,lon per waypoint; active %d\n", g_route.active);
  for(int i = 0; i < g_route.n; i++) fprintf(f, "%.6f,%.6f\n", g_route.p[i].lat, g_route.p[i].lon);
  fclose(f);
}

static void route_load(void) {
  FILE* f = fopen(ROUTE_FILE, "r");
  if(!f) return;
  char line[64];
  while(fgets(line, sizeof(line), f) && g_route.n < ROUTE_MAX) {
    if(line[0] == '#') continue;
    double la, lo;
    if(sscanf(line, "%lf,%lf", &la, &lo) == 2 && fabs(la) <= 85 && fabs(lo) <= 180) {
      g_route.p[g_route.n].lat = la;
      g_route.p[g_route.n].lon = lo;
      g_route.n++;
    }
  }
  fclose(f);
  ESP_LOGI(TAG, "route: %d waypoints", g_route.n);
}

void route_insert(int at, double lat, double lon) {
  if(g_route.n >= ROUTE_MAX || at < 0 || at > g_route.n) return;
  memmove(&g_route.p[at + 1], &g_route.p[at], sizeof(g_route.p[0]) * (g_route.n - at));
  g_route.p[at].lat = lat;
  g_route.p[at].lon = lon;
  g_route.n++;
  if(g_route.active >= at && g_route.active >= 0) g_route.active++;
  route_save();
}

void route_delete(int i) {
  if(i < 0 || i >= g_route.n) return;
  memmove(&g_route.p[i], &g_route.p[i + 1], sizeof(g_route.p[0]) * (g_route.n - i - 1));
  g_route.n--;
  if(g_route.active > i) g_route.active--;
  if(g_route.active >= g_route.n) g_route.active = -1;
  route_save();
}

void route_clear(void) {
  g_route.n = 0;
  g_route.active = -1;
  route_save();
}

// Starts at the waypoint closest ahead: the first one, or the nearest if we are already along the route
void route_start(void) {
  if(!g_route.n) return;
  nav_state_t s = nav_snapshot();
  int best = 0;
  if(s.gpsFix) {
    double bd = 1e9;
    for(int i = 0; i < g_route.n; i++) {
      double d = nav_dist_nm(s.lat, s.lon, g_route.p[i].lat, g_route.p[i].lon);
      if(d < bd) { bd = d; best = i; }
    }
    if(best < g_route.n - 1 && bd < ARRIVE_NM) best++;
  }
  g_route.active = best;
  route_save();
}

void route_stop(void) {
  g_route.active = -1;
  route_save();
}

void track_clear(void) {
  g_track.n = 0;
  g_track.head = 0;
  g_track.total = 0;
  g_track.id++;
  nav_state_t s = nav_snapshot();
  if(s.sdOk) remove(TRACK_FILE);
}

void mob_set(void) {
  nav_state_t s = nav_snapshot();
  if(!s.gpsFix) return;
  g_mob.active = true;
  g_mob.lat = s.lat;
  g_mob.lon = s.lon;
  g_mob.us = esp_timer_get_time();
  ESP_LOGW(TAG, "MOB at %.6f %.6f", s.lat, s.lon);
}

void mob_clear(void) { g_mob.active = false; }

// Once a second: the track, and the next waypoint when this one is reached
void route_tick(void) {
  static int64_t lastTrackUs = 0;
  nav_state_t s = nav_snapshot();
  if(!s.gpsFix) return;
  int64_t now = esp_timer_get_time();
  // Track
  bool add = g_track.n == 0;
  if(!add) {
    const track_pt_t* last = &g_track.p[(g_track.head + TRACK_MAX - 1) % TRACK_MAX];
    double m = nav_dist_nm(last->lat, last->lon, s.lat, s.lon) * 1852.0;
    add = m >= TRACK_MIN_M || (s.sog >= 0.5f && now - lastTrackUs > TRACK_MAX_S * 1000000LL && m > 3);
  }
  if(add && g_track.p) {
    g_track.p[g_track.head].lat = (float)s.lat;
    g_track.p[g_track.head].lon = (float)s.lon;
    g_track.head = (g_track.head + 1) % TRACK_MAX;
    if(g_track.n < TRACK_MAX) g_track.n++;
    g_track.total++;
    lastTrackUs = now;
    if(s.sdOk) {
      FILE* f = fopen(TRACK_FILE, "a");
      if(f) {
        fprintf(f, "%02d:%02d:%02d,%.6f,%.6f,%.1f,%.0f\n", s.utcH, s.utcM, s.utcS, s.lat, s.lon, s.sog, s.cog);
        fclose(f);
      }
    }
  }
  // Waypoint reached: on to the next, or the end of the route
  if(g_route.active >= 0 && g_route.active < g_route.n) {
    const route_pt_t* w = &g_route.p[g_route.active];
    if(nav_dist_nm(s.lat, s.lon, w->lat, w->lon) < ARRIVE_NM) {
      g_route.active = g_route.active + 1 < g_route.n ? g_route.active + 1 : -1;
      ESP_LOGI(TAG, "waypoint reached, next %d", g_route.active);
      route_save();
    }
  }
}

void route_init(void) {
  g_route.active = -1;
  g_track.id = (uint32_t)(esp_timer_get_time() & 0xFFFF) + 1;  // a new id after each start: the web app reloads the track
  g_track.p = heap_caps_calloc(TRACK_MAX, sizeof(track_pt_t), MALLOC_CAP_SPIRAM);
  route_load();
  // The track of the last hours from the card, so that it survives a restart
  FILE* f = fopen(TRACK_FILE, "r");
  if(f && g_track.p) {
    char line[96];
    int h, m, sec;
    double la, lo;
    while(fgets(line, sizeof(line), f)) {
      if(sscanf(line, "%d:%d:%d,%lf,%lf", &h, &m, &sec, &la, &lo) == 5) {
        g_track.p[g_track.head].lat = (float)la;
        g_track.p[g_track.head].lon = (float)lo;
        g_track.head = (g_track.head + 1) % TRACK_MAX;
        if(g_track.n < TRACK_MAX) g_track.n++;
        g_track.total++;
      }
    }
    fclose(f);
    ESP_LOGI(TAG, "track: %d points from the card", g_track.n);
  } else if(f) {
    fclose(f);
  }
}

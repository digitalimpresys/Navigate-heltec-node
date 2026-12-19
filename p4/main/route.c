// The track of our boat and the man overboard point (waypoints and routes: plan.c).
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

#define TRACK_FILE "/sdcard/navigate/track.csv"
#define TRACK_MIN_M 15.0      // a new track point after this distance...
#define TRACK_MAX_S 60        // ...or this time while moving

static const char* TAG = "route";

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
  plan_tick();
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
  (void)0;
}

void route_init(void) {
  g_track.id = (uint32_t)(esp_timer_get_time() & 0xFFFF) + 1;  // a new id after each start: the web app reloads the track
  g_track.p = heap_caps_calloc(TRACK_MAX, sizeof(track_pt_t), MALLOC_CAP_SPIRAM);
  plan_init();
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

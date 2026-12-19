// NMEA sentences from the modem: RMC and GGA from the GPS, HDM/HDG, XDR (PITCH, ROLL), ROT and PNVIMU
// from the Giroscopio Esp-Now. Any talker id.
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_timer.h"
#include "nav.h"

#define MAX_FIELDS 24

bool nmea_checksum_ok(const char* s) {
  if(*s != '$') return false;
  uint8_t ck = 0;
  const char* p = s + 1;
  while(*p && *p != '*') ck ^= (uint8_t)*p++;
  if(*p != '*' || !isxdigit((unsigned char)p[1]) || !isxdigit((unsigned char)p[2])) return false;
  char hex[3] = {p[1], p[2], 0};
  return (uint8_t)strtoul(hex, NULL, 16) == ck;
}

// Copies the sentence into buf and splits it in place; f[0] is the id ("GNRMC")
static int fields(const char* s, char* buf, size_t size, char** f) {
  strncpy(buf, s + 1, size - 1);
  buf[size - 1] = '\0';
  char* star = strchr(buf, '*');
  if(star) *star = '\0';
  int n = 0;
  char* p = buf;
  while(n < MAX_FIELDS) {
    f[n++] = p;
    char* c = strchr(p, ',');
    if(!c) break;
    *c = '\0';
    p = c + 1;
  }
  return n;
}

// ddmm.mmmm + hemisphere -> signed degrees
static double coord(const char* v, const char* hemi) {
  if(!*v) return NAN;
  double x = atof(v);
  int deg = (int)(x / 100);
  double d = deg + (x - deg * 100) / 60.0;
  if(*hemi == 'S' || *hemi == 'W') d = -d;
  return d;
}

static int64_t heltecFixUs = 0;

static void gps_parse(const char* s, bool fromHeltec);
static int64_t netFixUs = 0;

void nmea_gps(const char* s) { gps_parse(s, true); }

// Network GPS (AIS receiver, router): with "auto" only while the Heltec has had no fix for 5 s
// Several network sources may send a position (the AIS receiver's own GPS, the router): one without a fix (RMC
// "V", GGA quality 0) is ignored while another one has given a fix in the last 5 s.
static bool net_has_fix(const char* s) {
  char buf[128], *f[MAX_FIELDS];
  int n = fields(s, buf, sizeof(buf), f);
  if(n < 7 || strlen(f[0]) != 5) return false;
  if(!strcmp(f[0] + 2, "RMC")) return f[2][0] == 'A';
  if(!strcmp(f[0] + 2, "GGA")) return atoi(f[6]) > 0;
  return false;
}
// With the network GPS ticked it comes first; the Heltec's GPS is used when the network has given no fix for 5 s.
bool nmea_gps_net(const char* s) {
  if(!settings_get().useNetGps || !nmea_checksum_ok(s)) return false;
  bool fix = net_has_fix(s);
  int64_t now = esp_timer_get_time();
  if(fix) netFixUs = now;
  else if(netFixUs && now - netFixUs < 5000000) return false;  // another network source has the fix
  else if(heltecFixUs && now - heltecFixUs < 5000000) return false;  // no network fix: the Heltec's stays
  gps_parse(s, false);
  return fix;
}

static void gps_parse(const char* s, bool fromHeltec) {
  if(fromHeltec) {
    nav_settings_t c = settings_get();
    if(!c.useHeltec) return;
    if(c.useNetGps && netFixUs && esp_timer_get_time() - netFixUs < 5000000) return;  // the network's fix comes first
  }
  if(!nmea_checksum_ok(s)) return;
  char buf[128], *f[MAX_FIELDS];
  int n = fields(s, buf, sizeof(buf), f);
  if(n < 2 || strlen(f[0]) != 5) return;
  const char* type = f[0] + 2;
  int64_t now = esp_timer_get_time();
  if(strcmp(type, "RMC") == 0 && n >= 10) {
    // RMC,time,status,lat,N,lon,E,sog,cog,date
    bool fix = f[2][0] == 'A';
    double lat = coord(f[3], f[4]), lon = coord(f[5], f[6]);
    NAV_LOCK();
    if(strlen(f[1]) >= 6) {
      g_nav.utcH = (f[1][0] - '0') * 10 + (f[1][1] - '0');
      g_nav.utcM = (f[1][2] - '0') * 10 + (f[1][3] - '0');
      g_nav.utcS = (f[1][4] - '0') * 10 + (f[1][5] - '0');
      g_nav.utcValid = true;
    }
    g_nav.gpsFix = fix && !isnan(lat) && !isnan(lon);
    if(fromHeltec && g_nav.gpsFix) heltecFixUs = now;
    if(g_nav.gpsFix) {
      g_nav.lat = lat;
      g_nav.lon = lon;
      g_nav.sog = *f[7] ? atof(f[7]) : 0;
      g_nav.cog = *f[8] ? atof(f[8]) : -1;
    }
    g_nav.gpsLastUs = now;
    NAV_UNLOCK();
  } else if(strcmp(type, "GGA") == 0 && n >= 9) {
    // GGA,time,lat,N,lon,E,quality,sats,hdop
    NAV_LOCK();
    g_nav.sats = atoi(f[7]);
    g_nav.hdop = *f[8] ? atof(f[8]) : 0;
    if(atoi(f[6]) == 0) g_nav.gpsFix = false;
    g_nav.gpsLastUs = now;
    NAV_UNLOCK();
  }
}

void nmea_imu(const char* s) {
  if(!settings_get().useCompass) {
    NAV_LOCK(); g_nav.hdgValid = false; NAV_UNLOCK();
    return;
  }
  if(!nmea_checksum_ok(s)) return;
  char buf[128], *f[MAX_FIELDS];
  int n = fields(s, buf, sizeof(buf), f);
  if(n < 2) return;
  int64_t now = esp_timer_get_time();
  if(strcmp(f[0], "PNVIMU") == 0) {
    if(n > 2) { NAV_LOCK(); g_nav.imuCal = atoi(f[2]); g_nav.imuLastUs = now; NAV_UNLOCK(); }
    return;
  }
  if(strlen(f[0]) != 5) return;
  const char* type = f[0] + 2;
  if((strcmp(type, "HDM") == 0 || strcmp(type, "HDG") == 0) && *f[1]) {
    float h = fmodf(atof(f[1]) + 360.0f, 360.0f);
    NAV_LOCK(); g_nav.hdg = h; g_nav.hdgValid = true; g_nav.imuLastUs = now; NAV_UNLOCK();
  } else if(strcmp(type, "XDR") == 0) {
    // Groups of four: type, value, unit, name
    for(int i = 1; i + 3 < n; i += 4) {
      if(strcmp(f[i], "A") != 0 || !*f[i + 1]) continue;
      float v = atof(f[i + 1]);
      NAV_LOCK();
      if(strcmp(f[i + 3], "PITCH") == 0) g_nav.pitch = v;
      else if(strcmp(f[i + 3], "ROLL") == 0) g_nav.roll = v;
      g_nav.imuLastUs = now;
      NAV_UNLOCK();
    }
  } else if(strcmp(type, "ROT") == 0 && *f[1]) {
    if(n >= 3 && f[2][0] == 'V') return;
    float r = atof(f[1]);
    NAV_LOCK(); g_nav.rot = r; g_nav.imuLastUs = now; NAV_UNLOCK();
  }
}

// NMEA 2000 bridge over ESP-NOW: an ESP32 with a CAN transceiver (repository Esp-Now/ponte-nmea2000) listens
// to the boat's NMEA 2000 network without transmitting and broadcasts, on the compass channel, NMEA 0183
// sentences: the instruments once a second and the AIS ships as they arrive.
//   $IIDPT,12.3,0.4*hh                  depth below the transducer, offset (m; + = to the waterline, - = to the keel)
//   $IIVHW,,T,,M,5.2,N,9.6,K*hh         speed through the water
//   $IIMWV,42.0,R,14.2,N,A*hh           apparent wind (angle from the bow 0-360, knots)
//   $IIMWV,61.0,T,10.1,N,A*hh           true wind, angle from the bow
//   $IIMWD,301.0,T,,M,10.1,N,5.2,M*hh   true wind direction (true or magnetic), knots
//   $IIMTW,17.5,C*hh                    water temperature
//   $IIXDR,C,21.0,C,AIRTEMP,P,1.0132,B,BARO,U,12.60,V,BATTERY*hh
//   $PNVN2K,123,45*hh                   counter, NMEA 2000 messages per second at the bridge
//   !AIVDM,...                          AIS ships (decoded in nav_ais.h)
// The ESP-NOW receive callback is the compass one (nav_imu.h): packets without a heading come here through
// imuOtherPacket(), are queued, and are read in the loop (n2kLoop), never in the WiFi task.
// Like the compass, the bridge is heard only while the radio is on channel 1 (node's own network).
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "nav_ais.h"

#define N2K_FRESH_MS 10000UL   // a value older than this is not shown
#define N2K_LOST_MS 10000UL    // bridge silent this long: "lost"

struct N2kVal { float v = 0; unsigned long ms = 0; };

struct N2kData {
  N2kVal depth, stw, awa, aws, twa, tws, twd, waterTemp, airTemp, pressure, battery;
  bool twdMag = false;
  uint32_t packets = 0, bad = 0, rate = 0, seq = 0;
  unsigned long lastMs = 0;     // last packet of any kind, 0 = never
};

static N2kData n2k;
static AisDecoder aisDecoder;
static QueueHandle_t n2kQueue = nullptr;
struct N2kPacket { uint8_t len; char data[251]; };

static void aisReceived(const AisMsg& m);   // in main.cpp: adds or updates the ship

// Called by nav_imu.h in the WiFi task for an ESP-NOW packet that carried no heading
void imuOtherPacket(const uint8_t* data, int len) {
  if(!n2kQueue || len <= 0) return;
  N2kPacket p;
  p.len = min(len, 250);
  memcpy(p.data, data, p.len);
  p.data[p.len] = 0;
  xQueueSend(n2kQueue, &p, 0);   // queue full: dropped
}

static void n2kBegin() {
  if(!n2kQueue) n2kQueue = xQueueCreate(10, sizeof(N2kPacket));
}

// Times are millis(), 0 = never; compared with a sign, so a value stored in this very millisecond is fresh
static unsigned long n2kNow() { unsigned long t = millis(); return t ? t : 1; }
static bool n2kFresh(const N2kVal& x) { return x.ms && (long)(millis() - x.ms) < (long)N2K_FRESH_MS; }
static bool n2kHeard() { return n2k.lastMs != 0; }
static bool n2kAlive() { return n2k.lastMs && (long)(millis() - n2k.lastMs) < (long)N2K_LOST_MS; }

static void n2kSet(N2kVal& x, const char* s, float scale = 1) {
  if(!s || !*s) return;
  x.v = atof(s) * scale;
  x.ms = n2kNow();
}

static bool n2kChecksumOk(const char* s) {
  uint8_t ck = 0;
  const char* p = s + 1;
  while(*p && *p != '*') ck ^= (uint8_t)*p++;
  if(*p != '*' || !isxdigit((unsigned char)p[1]) || !isxdigit((unsigned char)p[2])) return false;
  return (uint8_t)strtoul(p + 1, nullptr, 16) == ck;
}

// One $ sentence, checksum already checked; fields split in place
static void n2kSentence(char* line) {
  char* star = strchr(line, '*');
  if(star) *star = 0;
  char* f[20];
  int n = 0;
  for(char* p = line + 1; n < 20; ) {
    f[n++] = p;
    char* c = strchr(p, ',');
    if(!c) break;
    *c = 0;
    p = c + 1;
  }
  if(n < 2) return;
  if(strcmp(f[0], "PNVN2K") == 0) {
    n2k.seq = strtoul(f[1], nullptr, 10);
    if(n > 2) n2k.rate = strtoul(f[2], nullptr, 10);
    return;
  }
  if(strlen(f[0]) != 5) return;
  const char* t = f[0] + 2;
  if(strcmp(t, "DPT") == 0) {
    if(!*f[1]) return;
    float off = n > 2 && *f[2] ? atof(f[2]) : 0;
    n2k.depth.v = atof(f[1]) + off;   // + offset: from the waterline; - offset: under the keel, as the instruments show it
    n2k.depth.ms = n2kNow();
  } else if(strcmp(t, "VHW") == 0) {
    if(n > 5) n2kSet(n2k.stw, f[5]);
  } else if(strcmp(t, "MWV") == 0) {
    if(n < 6 || f[5][0] != 'A' || !*f[1] || !*f[3]) return;
    float scale = f[4][0] == 'M' ? 1.943844f : f[4][0] == 'K' ? 0.539957f : 1.0f;
    if(f[2][0] == 'R') { n2kSet(n2k.awa, f[1]); n2kSet(n2k.aws, f[3], scale); }
    else if(f[2][0] == 'T') { n2kSet(n2k.twa, f[1]); n2kSet(n2k.tws, f[3], scale); }
  } else if(strcmp(t, "MWD") == 0) {
    if(n < 6) return;
    if(*f[1]) { n2kSet(n2k.twd, f[1]); n2k.twdMag = false; }
    else if(*f[3]) { n2kSet(n2k.twd, f[3]); n2k.twdMag = true; }
    else return;
    if(*f[5]) n2kSet(n2k.tws, f[5]);
  } else if(strcmp(t, "MTW") == 0) {
    n2kSet(n2k.waterTemp, f[1]);
  } else if(strcmp(t, "XDR") == 0) {
    for(int i = 1; i + 3 < n; i += 4) {
      if(!*f[i + 1]) continue;
      const char* name = f[i + 3];
      if(f[i][0] == 'C' && strcmp(name, "AIRTEMP") == 0) n2kSet(n2k.airTemp, f[i + 1]);
      else if(f[i][0] == 'P' && strcmp(name, "BARO") == 0) n2kSet(n2k.pressure, f[i + 1], f[i + 2][0] == 'B' ? 1000.0f : 0.01f); // hPa
      else if(f[i][0] == 'U' && strcmp(name, "BATTERY") == 0) n2kSet(n2k.battery, f[i + 1]);
    }
  }
}

// From the loop: reads the queued packets
static void n2kLoop() {
  if(!n2kQueue) return;
  N2kPacket p;
  while(xQueueReceive(n2kQueue, &p, 0) == pdTRUE) {
    bool mine = false;
    char* save = nullptr;
    for(char* line = strtok_r(p.data, "\r\n", &save); line; line = strtok_r(nullptr, "\r\n", &save)) {
      if(line[0] == '!') {
        AisMsg m;
        if(aisDecoder.feed(line, m)) aisReceived(m);
        mine = true;
      } else if(line[0] == '$') {
        if(!n2kChecksumOk(line)) { n2k.bad++; continue; }
        if(strncmp(line + 1, "PNVN2K", 6) == 0) mine = true;
        n2kSentence(line);
      }
    }
    if(mine) {
      n2k.packets++;
      n2k.lastMs = n2kNow();
    }
  }
}

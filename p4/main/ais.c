// AIS: !AIVDM sentences (the ships around), as the QK-A026+ sends them. Multi-sentence messages are put back
// together; the 6-bit payload is decoded for:
//   1, 2, 3  class A position report        18  class B position report
//   5        class A name and ship type     19  class B extended report (position and name)
//   24       class B name (part A) and ship type (part B)
// !AIVDO (our own ship, if we have a transponder) is ignored: our position comes from the GPS.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "nav.h"

static const char* TAG = "ais";

static uint8_t bits[128];   // payload as 6-bit values, up to 5 sentences
static int nbits = 0;
static int fragExpected = 0, fragNext = 0;
static char fragSeq = 0, fragChannel = 0;

static void add_payload(const char* p, int fill) {
  for(; *p && *p != ','; p++) {
    int v = *p - 48;
    if(v > 40) v -= 8;
    if(v < 0 || v > 63) continue;
    if(nbits / 6 >= (int)sizeof(bits)) return;
    bits[nbits / 6] = (uint8_t)v;
    nbits += 6;
  }
  nbits -= fill;
}

static uint32_t u(int start, int len) {
  uint32_t v = 0;
  for(int i = start; i < start + len; i++) {
    if(i >= nbits) return v << (start + len - i);
    v = (v << 1) | ((bits[i / 6] >> (5 - i % 6)) & 1);
  }
  return v;
}

static int32_t s(int start, int len) {
  uint32_t v = u(start, len);
  if(v & (1u << (len - 1))) return (int32_t)(v | ~((1u << len) - 1));
  return (int32_t)v;
}

// 6-bit text, trailing '@' and spaces removed
static void text(int start, int chars, char* out, size_t size) {
  size_t n = 0;
  for(int i = 0; i < chars && n + 1 < size; i++) {
    uint32_t c = u(start + 6 * i, 6);
    out[n++] = (char)(c < 32 ? c + 64 : c);
  }
  out[n] = '\0';
  while(n && (out[n - 1] == '@' || out[n - 1] == ' ')) out[--n] = '\0';
  for(char* p = out; *p; p++) if(*p == '@') *p = ' ';
}

static void position(uint32_t mmsi, int lonBit, int latBit, int sogBit, int cogBit) {
  int32_t lon = s(lonBit, 28), lat = s(latBit, 27);
  uint32_t sog = u(sogBit, 10), cog = u(cogBit, 12);
  if(lon == 181 * 600000 || lat == 91 * 600000) return;  // not available
  double la = lat / 600000.0, lo = lon / 600000.0;
  if(fabs(la) > 90 || fabs(lo) > 180) return;
  float kn = sog == 1023 ? 0 : sog / 10.0f;
  float c = cog >= 3600 ? 0 : cog / 10.0f;
  traffic_ais_position(mmsi, la, lo, c, kn);
}

static void decode(void) {
  if(nbits < 38) return;
  uint32_t type = u(0, 6), mmsi = u(8, 30);
  char name[21];
  switch(type) {
    case 1: case 2: case 3:
      if(nbits >= 168) position(mmsi, 61, 89, 50, 116);
      break;
    case 18:
      if(nbits >= 168) position(mmsi, 57, 85, 46, 112);
      break;
    case 19:
      if(nbits >= 312) {
        position(mmsi, 57, 85, 46, 112);
        text(143, 20, name, sizeof(name));
        traffic_ais_static(mmsi, name, (uint8_t)u(263, 8));
      }
      break;
    case 5:
      if(nbits >= 424) {
        text(112, 20, name, sizeof(name));
        traffic_ais_static(mmsi, name, (uint8_t)u(232, 8));
      }
      break;
    case 24:
      if(u(38, 2) == 0 && nbits >= 160) {
        text(40, 20, name, sizeof(name));
        traffic_ais_static(mmsi, name, 0);
      } else if(u(38, 2) == 1 && nbits >= 48) {
        traffic_ais_static(mmsi, NULL, (uint8_t)u(40, 8));
      }
      break;
  }
}

// !AIVDM,count,number,seq,channel,payload,fill*hh
void ais_feed(const char* sentence) {
  if(strncmp(sentence + 3, "VDM", 3) != 0 || !nmea_checksum_ok(sentence)) return;
  const char* f[7];
  int n = 0;
  const char* p = sentence;
  while(n < 7 && (p = strchr(p, ','))) f[n++] = ++p;
  if(n < 6) return;
  int count = atoi(f[0]), number = atoi(f[1]);
  char seq = f[2][0] == ',' ? 0 : f[2][0];
  char channel = f[3][0];
  int fill = atoi(f[5]);
  if(count < 1 || count > 5 || number < 1 || number > count) return;
  if(number == 1) {
    nbits = 0;
    fragExpected = count;
    fragNext = 1;
    fragSeq = seq;
    fragChannel = channel;
  } else if(number != fragNext || count != fragExpected || seq != fragSeq || channel != fragChannel) {
    fragNext = 0;  // a missing piece: drop the message
    return;
  }
  add_payload(f[4], number == count ? fill : 0);
  fragNext++;
  if(number == count) {
    decode();
    fragNext = 0;
  }
}

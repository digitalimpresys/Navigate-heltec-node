// AIS: decodes NMEA 0183 !AIVDM sentences (ITU-R M.1371), the form every AIS receiver gives. Today they come
// from the NMEA 2000 bridge over ESP-NOW (repository Esp-Now/ponte-nmea2000), which turns the AIS PGNs of
// the boat network back into !AIVDM; any other AIS receiver would give the same sentences.
// Types read: 1, 2, 3 (class A position), 18 and 19 (class B position), 5 (class A static data),
// 24 (class B static data: part A name, part B call sign and type). Others are ignored.
// Plain C++, no Arduino: also built on a PC for the tests.
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

struct AisMsg {
  uint8_t type = 0;
  uint32_t mmsi = 0;
  bool hasPos = false, classB = false;
  double lat = 0, lon = 0;        // degrees
  float sog = NAN, cog = NAN;     // knots, degrees; NAN = not available
  float hdg = NAN;                // degrees true, NAN = not available
  uint8_t navStatus = 15;
  bool hasName = false, hasStatic = false;
  char name[21] = "", callsign[8] = "";
  uint8_t shipType = 0;
  uint16_t length = 0, beam = 0;  // metres, 0 = not known
};

struct AisDecoder {
  uint8_t bits[64];
  int nbits = 0;
  // Pending multi-sentence message
  char pend[160];
  int pendLen = 0, pendTotal = 0, pendNext = 0, pendSeq = -1;
  uint32_t sentences = 0, messages = 0, bad = 0;

  uint32_t u(int start, int len) const {
    uint32_t v = 0;
    for(int i = start; i < start + len; i++) v = (v << 1) | ((i < nbits && (bits[i >> 3] & (0x80 >> (i & 7)))) ? 1 : 0);
    return v;
  }
  int32_t s(int start, int len) const {
    uint32_t v = u(start, len);
    if(v & (1u << (len - 1))) v |= ~((1u << len) - 1);
    return (int32_t)v;
  }
  void text(int start, int chars, char* out) const {
    int n = 0;
    for(int i = 0; i < chars && start + i * 6 + 6 <= nbits; i++) {
      int c = u(start + i * 6, 6);
      out[n++] = c < 32 ? c + 64 : c;
    }
    out[n] = 0;
    while(n > 0 && (out[n - 1] == '@' || out[n - 1] == ' ')) out[--n] = 0;
    for(int i = 0; i < n; i++) {   // names travel inside JSON
      char& c = out[i];
      if(c == '"' || c == '\\' || c == '<' || c == '>' || c == '&' || c == '@') c = ' ';
    }
  }

  bool unarmor(const char* p, int len, int fill) {
    nbits = 0;
    memset(bits, 0, sizeof bits);
    for(int i = 0; i < len; i++) {
      int v = (unsigned char)p[i] - 48;
      if(v > 40) v -= 8;
      if(v < 0 || v > 63 || nbits + 6 > (int)sizeof(bits) * 8) return false;
      for(int k = 5; k >= 0; k--, nbits++) if((v >> k) & 1) bits[nbits >> 3] |= 0x80 >> (nbits & 7);
    }
    nbits -= fill;
    return nbits > 38;
  }

  bool decodePos(AisMsg& m, int latBit, int lonBit, int sogBit, int cogBit, int hdgBit) {
    int32_t lon = s(lonBit, 28), lat = s(latBit, 27);
    uint32_t sog = u(sogBit, 10), cog = u(cogBit, 12), hdg = u(hdgBit, 9);
    if(lon == 181 * 600000 || lat == 91 * 600000 || abs(lon) > 180 * 600000 || abs(lat) > 90 * 600000) return true;
    m.hasPos = true;
    m.lat = lat / 600000.0;
    m.lon = lon / 600000.0;
    if(sog != 1023) m.sog = sog / 10.0f;
    if(cog < 3600) m.cog = cog / 10.0f;
    if(hdg < 360) m.hdg = hdg;
    return true;
  }

  bool decode(AisMsg& m) {
    m = AisMsg();
    m.type = u(0, 6);
    m.mmsi = u(8, 30);
    switch(m.type) {
      case 1: case 2: case 3:
        if(nbits < 168) return false;
        m.navStatus = u(38, 4);
        return decodePos(m, 89, 61, 50, 116, 128);
      case 18:
        if(nbits < 168) return false;
        m.classB = true;
        return decodePos(m, 85, 57, 46, 112, 124);
      case 19:
        if(nbits < 312) return false;
        m.classB = true;
        decodePos(m, 85, 57, 46, 112, 124);
        text(143, 20, m.name); m.hasName = m.name[0] != 0;
        m.shipType = u(263, 8); m.hasStatic = true;
        m.length = u(271, 9) + u(280, 9); m.beam = u(289, 6) + u(295, 6);
        return true;
      case 5:
        if(nbits < 420) return false;
        text(70, 7, m.callsign);
        text(112, 20, m.name); m.hasName = m.name[0] != 0;
        m.shipType = u(232, 8); m.hasStatic = true;
        m.length = u(240, 9) + u(249, 9); m.beam = u(258, 6) + u(264, 6);
        return true;
      case 24:
        if(nbits < 160) return false;
        m.classB = true;
        if(u(38, 2) == 0) { text(40, 20, m.name); m.hasName = m.name[0] != 0; return true; }
        if(u(38, 2) == 1 && nbits >= 162) {
          m.shipType = u(40, 8); m.hasStatic = true;
          text(90, 7, m.callsign);
          m.length = u(132, 9) + u(141, 9); m.beam = u(150, 6) + u(156, 6);
          return true;
        }
        return false;
    }
    return false;
  }

  // One sentence without its line end. Returns true when a whole message was decoded into m.
  bool feed(const char* line, AisMsg& m) {
    if(line[0] != '!' || strncmp(line + 3, "VDM,", 4) != 0) return false;   // VDO is our own ship: not a target
    // Checksum
    const char* star = strchr(line, '*');
    if(!star || !star[1] || !star[2]) { bad++; return false; }
    uint8_t ck = 0;
    for(const char* p = line + 1; p < star; p++) ck ^= (uint8_t)*p;
    if((uint8_t)strtoul(star + 1, nullptr, 16) != ck) { bad++; return false; }
    sentences++;
    // Fields: !AIVDM,total,num,seq,channel,payload,fill
    const char* f[7];
    int n = 0;
    const char* p = line;
    while(n < 7 && p < star) {
      f[n++] = p;
      const char* c = (const char*)memchr(p, ',', star - p);
      if(!c) break;
      p = c + 1;
    }
    if(n < 7) { bad++; return false; }
    int total = atoi(f[1]), num = atoi(f[2]);
    int seq = *f[3] && *f[3] != ',' ? atoi(f[3]) : -1;
    const char* pay = f[5];
    int payLen = (int)(f[6] - 1 - pay);
    int fill = atoi(f[6]);
    if(total < 1 || num < 1 || num > total || payLen <= 0) { bad++; return false; }
    if(total == 1) {
      if(!unarmor(pay, payLen, fill)) { bad++; return false; }
    } else {
      if(num == 1) { pendLen = 0; pendTotal = total; pendNext = 1; pendSeq = seq; }
      if(pendTotal != total || seq != pendSeq || num != pendNext || pendLen + payLen > (int)sizeof(pend)) { pendTotal = 0; return false; }
      memcpy(pend + pendLen, pay, payLen);
      pendLen += payLen;
      pendNext++;
      if(num < total) return false;
      pendTotal = 0;
      if(!unarmor(pend, pendLen, fill)) { bad++; return false; }
    }
    if(!decode(m) || m.mmsi == 0) return false;
    messages++;
    return true;
  }
};

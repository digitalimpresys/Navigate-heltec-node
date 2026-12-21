// LoRa traffic, as Navigate Core Basic on the Heltec (include/traffic_packet.h there, version 1):
// - the other nodes' position packets ('N','P', 34 bytes) from the modem's RX lines become targets;
// - our own position goes out every 10 s when moving, 30 s when stopped (TX lines to the modem);
// - mesh: a packet with ttl left is relayed once, after a random wait, unless somebody else did it first;
// - collision alarm: closest point of approach (CPA) and time to it (TCPA) on a local flat plane.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nav.h"

#define MESH_TTL 2
#define MESH_SEEN_SIZE 24
#define MESH_RELAY_SIZE 4
#define TX_MOVING_US 10000000LL
#define TX_STOPPED_US 30000000LL
#define MOVING_MIN_KN 0.5f
#define STALE_US 60000000LL
#define EXPIRE_US 180000000LL
#define MUTE_US 600000000LL

static const char* TAG = "traffic";
static const uint8_t SLEEP_MINUTES[8] = {0, 1, 2, 5, 10, 15, 30, 60};

typedef struct __attribute__((packed)) {
  uint8_t magic[2];   // 'N','P'
  uint8_t version;    // 1
  uint8_t ttl;
  uint32_t id;
  uint8_t seq;
  uint8_t flags;      // bit 0 simulated, bits 1-2 node type, bits 3-5 sleeping node
  int32_t lat, lon;   // degrees * 1e7
  uint16_t cog;       // tenths of a degree
  uint16_t sog;       // hundredths of a knot
  char name[NAV_NAME_LEN];
} traffic_packet_t;
_Static_assert(sizeof(traffic_packet_t) == 34, "LoRa packet must be 34 bytes");

typedef struct { uint32_t id; uint8_t seq; int64_t us; bool used; } seen_t;
typedef struct { traffic_packet_t pkt; int64_t due; bool used; } relay_t;
typedef struct { target_t t; int64_t staleUs, expireUs, mutedUntil; bool used; } slot_t;

static slot_t slots[MAX_TARGETS];
static seen_t seen[MESH_SEEN_SIZE];
static relay_t relays[MESH_RELAY_SIZE];
static SemaphoreHandle_t lock;
static volatile bool txBusy = false;
static int64_t txStartUs = 0, nextOwnTx = 0;
static uint8_t ownSeq = 0;
static uint32_t txCount = 0;
static float lastCourse = 0;

static int64_t now_us(void) { return esp_timer_get_time(); }

float nav_heading(void) {
  nav_state_t s = nav_snapshot();
  int64_t now = now_us();
  if(s.hdgValid && s.imuLastUs && now - s.imuLastUs < 3000000) return s.hdg;
  if(s.gpsFix && s.cog >= 0 && s.sog >= MOVING_MIN_KN) lastCourse = s.cog;
  return lastCourse;
}

static bool already_seen(uint32_t id, uint8_t seq) {
  int64_t now = now_us();
  seen_t* slot = NULL;
  for(int i = 0; i < MESH_SEEN_SIZE; i++) {
    if(seen[i].used && seen[i].id == id) {
      if(now - seen[i].us < 60000000 && (uint8_t)(seen[i].seq - seq) < 16) return true;
      slot = &seen[i];
      break;
    }
  }
  if(!slot) {
    slot = &seen[0];
    for(int i = 0; i < MESH_SEEN_SIZE; i++) {
      if(!seen[i].used) { slot = &seen[i]; break; }
      if(seen[i].us < slot->us) slot = &seen[i];
    }
  }
  slot->used = true;
  slot->id = id;
  slot->seq = seq;
  slot->us = now;
  return false;
}

static void msg_receive(const uint8_t* data, size_t len);

static void sanitize(char* s) {
  for(; *s; s++) if((unsigned char)*s < 32 || (unsigned char)*s > 126 || *s == '"' || *s == '\\') *s = '?';
}

void traffic_rx(const char* hex, int rssi) {
  uint8_t b[128];
  size_t n = 0;
  while(hex[0] && hex[1] && hex[0] != ' ' && n < sizeof(b)) {
    char h[3] = {hex[0], hex[1], 0};
    b[n++] = (uint8_t)strtoul(h, NULL, 16);
    hex += 2;
  }
  if(n >= 4 && b[0] == 'N' && b[1] == 'M') { msg_receive(b, n); return; }
  if(n != sizeof(traffic_packet_t) || b[0] != 'N' || b[1] != 'P' || b[2] != 1) return;
  traffic_packet_t p;
  memcpy(&p, b, sizeof(p));
  nav_state_t s = nav_snapshot();
  if(p.id == s.modemId) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  if(already_seen(p.id, p.seq)) {
    for(int i = 0; i < MESH_RELAY_SIZE; i++)
      if(relays[i].used && relays[i].pkt.id == p.id && relays[i].pkt.seq == p.seq) relays[i].used = false;
    xSemaphoreGive(lock);
    return;
  }
  if(p.ttl > 0) {
    for(int i = 0; i < MESH_RELAY_SIZE; i++) {
      if(!relays[i].used) {
        relays[i].pkt = p;
        relays[i].pkt.ttl = p.ttl - 1;
        relays[i].due = now_us() + 300000 + (esp_random() % 1200000);
        relays[i].used = true;
        break;
      }
    }
  }
  slot_t* sl = NULL;
  for(int i = 0; i < MAX_TARGETS; i++) if(slots[i].used && !slots[i].t.ais && slots[i].t.id == p.id) sl = &slots[i];
  if(!sl) for(int i = 0; i < MAX_TARGETS; i++) if(!slots[i].used) { sl = &slots[i]; memset(sl, 0, sizeof(*sl)); break; }
  if(sl) {
    target_t* t = &sl->t;
    sl->used = true;
    t->id = p.id;
    memcpy(t->name, p.name, NAV_NAME_LEN);
    t->name[NAV_NAME_LEN - 1] = '\0';
    sanitize(t->name);
    t->type = (p.flags >> 1) & 3;
    if(t->type > 2) t->type = 0;
    t->simulated = p.flags & 1;
    t->lat = p.lat / 1e7;
    t->lon = p.lon / 1e7;
    t->cog = p.cog / 10.0f;
    t->sog = p.sog / 100.0f;
    t->lastUs = now_us();
    t->rssi = rssi;
    t->relayed = p.ttl < MESH_TTL;
    uint8_t m = SLEEP_MINUTES[(p.flags >> 3) & 7];
    sl->staleUs = m ? (m * 90LL + 30) * 1000000LL : STALE_US;
    sl->expireUs = m ? (m * 180LL + 60) * 1000000LL : EXPIRE_US;
    ESP_LOGI(TAG, "%s%s %.5f %.5f %.1f kn %.0f, %d dBm", t->name, t->relayed ? " (relayed)" : "", t->lat, t->lon,
             t->sog, t->cog, rssi);
  }
  xSemaphoreGive(lock);
}

void traffic_tx_result(bool ok) {
  if(txBusy && ok) txCount++;
  txBusy = false;
}

uint32_t traffic_tx_count(void) { return txCount; }
static uint32_t relayCount = 0;
uint32_t traffic_relay_count(void) { return relayCount; }

static void send_bytes(const uint8_t* b, size_t len) {
  char line[4 + 2 * 128 + 2];
  if(len > 128) return;
  strcpy(line, "TX ");
  for(size_t i = 0; i < len; i++) sprintf(line + 3 + 2 * i, "%02X", b[i]);
  strcat(line, "\n");
  txBusy = true;
  txStartUs = now_us();
  modem_send(line);
}

static void send_packet(const traffic_packet_t* p) { send_bytes((const uint8_t*)p, sizeof(*p)); }



// ---------- AIS ----------
// Ships from the AIS receiver share the table with the LoRa boats (id = MMSI, ais = true): the chart, the
// radar, the list and the collision alarm see them the same way.

#define AIS_STALE_US (6 * 60000000LL)
#define AIS_EXPIRE_US (12 * 60000000LL)

static slot_t* ais_slot(uint32_t mmsi) {
  for(int i = 0; i < MAX_TARGETS; i++) if(slots[i].used && slots[i].t.ais && slots[i].t.id == mmsi) return &slots[i];
  for(int i = 0; i < MAX_TARGETS; i++) {
    if(slots[i].used) continue;
    memset(&slots[i], 0, sizeof(slots[i]));
    slots[i].used = true;
    slots[i].t.ais = true;
    slots[i].t.id = mmsi;
    snprintf(slots[i].t.name, NAV_NAME_LEN, "%lu", (unsigned long)mmsi);
    slots[i].staleUs = AIS_STALE_US;
    slots[i].expireUs = AIS_EXPIRE_US;
    return &slots[i];
  }
  return NULL;  // full: LoRa boats keep their places
}

void traffic_ais_position(uint32_t mmsi, double lat, double lon, float cog, float sog) {
  if(!lock) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  slot_t* sl = ais_slot(mmsi);
  if(sl) {
    sl->t.lat = lat;
    sl->t.lon = lon;
    sl->t.cog = cog;
    sl->t.sog = sog;
    sl->t.lastUs = now_us();
    sl->t.rssi = 0;
  }
  xSemaphoreGive(lock);
}

void traffic_ais_static(uint32_t mmsi, const char* name, uint8_t shipType) {
  if(!lock) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  slot_t* sl = NULL;
  for(int i = 0; i < MAX_TARGETS; i++) if(slots[i].used && slots[i].t.ais && slots[i].t.id == mmsi) sl = &slots[i];
  if(sl) {  // only for ships already placed by a position report
    if(name && *name) {
      strncpy(sl->t.name, name, NAV_NAME_LEN - 1);
      sl->t.name[NAV_NAME_LEN - 1] = '\0';
      sanitize(sl->t.name);
    }
    if(shipType) sl->t.shipType = shipType;
  }
  xSemaphoreGive(lock);
}

// ---------- chat ----------

#define MSG_KIND_TEXT 0
#define MSG_KIND_RECEIVED 1
#define MSG_KIND_READ 2
#define MSG_RETRY_US 7000000LL
#define MSG_TRIES 4
#define MSG_KEEP 30
#define MSG_DEDUP_MARK 0x4D534721UL

typedef struct __attribute__((packed)) {
  uint8_t magic[2];   // 'N','M'
  uint8_t version;    // 1
  uint8_t ttl;
  uint32_t id;        // sender
  uint8_t seq;        // transmission number, for the mesh
  uint8_t kind;       // MSG_KIND_*
  uint32_t to;        // receiver, 0 = everybody
  uint8_t ref;        // message number
  char name[NAV_NAME_LEN];
  char text[MSG_TEXT_LEN];  // only the used part is transmitted
} msg_packet_t;
#define MSG_HEADER_LEN (sizeof(msg_packet_t) - MSG_TEXT_LEN)
_Static_assert(MSG_HEADER_LEN == 27, "message header must be 27 bytes");

typedef struct { msg_packet_t pkt; uint8_t len; int64_t due; bool used; } msg_queued_t;

static chat_msg_t chats[MSG_KEEP];
static int nChats = 0;
static msg_queued_t msgControl[6], msgRelay[3];
static uint8_t msgSeq, msgNumber;
static bool msgInit = false;
static uint32_t chatChanges = 0;

static void msg_counters(void) {
  if(msgInit) return;
  msgInit = true;
  msgSeq = esp_random() & 0xFF;
  msgNumber = esp_random() & 0xFF;
}

static void msg_clean(char* t) { for(; *t; t++) if(*t < ' ' || *t > '~') *t = '?'; }

static chat_msg_t* chat_add(void) {
  if(nChats == MSG_KEEP) { memmove(&chats[0], &chats[1], sizeof(chats[0]) * (MSG_KEEP - 1)); nChats--; }
  chat_msg_t* m = &chats[nChats++];
  memset(m, 0, sizeof(*m));
  chatChanges++;
  return m;
}

static void msg_header(msg_packet_t* p, uint8_t kind, uint32_t to, uint8_t ref) {
  msg_counters();
  nav_state_t s = nav_snapshot();
  memset(p, 0, sizeof(*p));
  p->magic[0] = 'N'; p->magic[1] = 'M';
  p->version = 1;
  p->ttl = MESH_TTL;
  p->id = s.modemId;
  p->seq = msgSeq++;
  p->kind = kind;
  p->to = to;
  p->ref = ref;
  settings_boat_name(p->name);
}

static void msg_control(uint8_t kind, uint32_t to, uint8_t ref, int64_t delayUs) {
  msg_queued_t* q = &msgControl[0];
  for(int i = 0; i < 6; i++) if(!msgControl[i].used) { q = &msgControl[i]; break; }
  msg_header(&q->pkt, kind, to, ref);
  q->len = MSG_HEADER_LEN + 1;
  q->due = now_us() + delayUs;
  q->used = true;
}

// Called with the lock held
static void msg_receive_locked(const uint8_t* data, size_t len) {
  if(len < MSG_HEADER_LEN + 1 || len > sizeof(msg_packet_t)) return;
  msg_packet_t p;
  memset(&p, 0, sizeof(p));
  memcpy(&p, data, len);
  p.name[NAV_NAME_LEN - 1] = '\0';
  p.text[MSG_TEXT_LEN - 1] = '\0';
  nav_state_t s = nav_snapshot();
  if(p.version != 1 || p.id == s.modemId) return;
  bool forMe = p.to == s.modemId && s.modemId != 0, forAll = p.to == 0;
  bool seen = already_seen(p.id ^ MSG_DEDUP_MARK, p.seq);
  if(p.kind == MSG_KIND_TEXT && (forMe || forAll)) {
    chat_msg_t* known = NULL;
    for(int i = 0; i < nChats; i++) if(!chats[i].mine && chats[i].peer == p.id && chats[i].number == p.ref) known = &chats[i];
    if(!known) {
      chat_msg_t* m = chat_add();
      m->toAll = forAll;
      m->unread = true;
      m->peer = p.id;
      strncpy(m->peerName, p.name, NAV_NAME_LEN - 1);
      msg_clean(m->peerName);
      strncpy(m->text, p.text, MSG_TEXT_LEN - 1);
      msg_clean(m->text);
      m->number = p.ref;
      m->status = MSG_INCOMING;
      m->us = now_us();
      ESP_LOGI(TAG, "message from %s%s: %s", m->peerName, forAll ? " (to all)" : "", m->text);
      if(forMe) msg_control(MSG_KIND_RECEIVED, p.id, p.ref, 200000 + esp_random() % 400000);
    } else if(forMe && !seen) {
      msg_control(known->unread ? MSG_KIND_RECEIVED : MSG_KIND_READ, p.id, p.ref, 200000 + esp_random() % 400000);
    }
  } else if((p.kind == MSG_KIND_RECEIVED || p.kind == MSG_KIND_READ) && forMe) {
    for(int i = 0; i < nChats; i++) {
      chat_msg_t* m = &chats[i];
      if(!m->mine || m->toAll || m->peer != p.id || m->number != p.ref) continue;
      uint8_t st = p.kind == MSG_KIND_READ ? MSG_READ : MSG_DELIVERED;
      if(m->status != MSG_READ && m->status != st) { m->status = st; chatChanges++; }
    }
  }
  if(!seen && !forMe && p.ttl > 0) {
    for(int i = 0; i < 3; i++) {
      if(msgRelay[i].used) continue;
      msgRelay[i].pkt = p;
      msgRelay[i].pkt.ttl--;
      msgRelay[i].len = len;
      msgRelay[i].due = now_us() + 300000 + esp_random() % 1200000;
      msgRelay[i].used = true;
      break;
    }
  }
}

static void msg_receive(const uint8_t* data, size_t len) {
  xSemaphoreTake(lock, portMAX_DELAY);
  msg_receive_locked(data, len);
  xSemaphoreGive(lock);
}

// Called with the lock held: the next chat packet to transmit, if any
static bool msg_next(uint8_t* buf, size_t* len) {
  int64_t now = now_us();
  for(int i = 0; i < 6; i++) {
    if(msgControl[i].used && now >= msgControl[i].due) {
      memcpy(buf, &msgControl[i].pkt, msgControl[i].len); *len = msgControl[i].len; msgControl[i].used = false;
      return true;
    }
  }
  for(int i = 0; i < nChats; i++) {
    chat_msg_t* m = &chats[i];
    if(!m->mine || m->status != MSG_PENDING || now < m->nextTry) continue;
    if(m->tries >= (m->toAll ? 2 : MSG_TRIES)) { m->status = m->toAll ? MSG_SENT : MSG_NO_ANSWER; chatChanges++; continue; }
    msg_packet_t p;
    msg_header(&p, MSG_KIND_TEXT, m->peer, m->number);
    strncpy(p.text, m->text, MSG_TEXT_LEN - 1);
    *len = MSG_HEADER_LEN + strlen(p.text) + 1;
    memcpy(buf, &p, *len);
    m->tries++;
    m->nextTry = now + MSG_RETRY_US + esp_random() % 1500000;
    return true;
  }
  for(int i = 0; i < 3; i++) {
    if(msgRelay[i].used && now >= msgRelay[i].due) {
      memcpy(buf, &msgRelay[i].pkt, msgRelay[i].len); *len = msgRelay[i].len; msgRelay[i].used = false;
      return true;
    }
  }
  return false;
}

void chat_send(uint32_t to, const char* toName, const char* text) {
  if(!text || !*text) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  msg_counters();
  chat_msg_t* m = chat_add();
  m->mine = true;
  m->toAll = to == 0;
  m->peer = to;
  strncpy(m->peerName, toName ? toName : "", NAV_NAME_LEN - 1);
  strncpy(m->text, text, MSG_TEXT_LEN - 1);
  msg_clean(m->text);
  m->number = msgNumber++;
  m->status = MSG_PENDING;
  m->nextTry = now_us();
  m->us = now_us();
  xSemaphoreGive(lock);
}

int chat_copy(chat_msg_t* out, int max) {
  if(!lock) return 0;
  xSemaphoreTake(lock, portMAX_DELAY);
  int n = nChats < max ? nChats : max;
  memcpy(out, &chats[nChats - n], sizeof(chat_msg_t) * n);
  xSemaphoreGive(lock);
  return n;
}

uint32_t chat_stamp(void) { return chatChanges; }

int chat_unread(void) {
  int n = 0;
  for(int i = 0; i < nChats; i++) if(chats[i].unread) n++;
  return n;
}

void chat_mark_all_read(void) {
  if(!lock) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  for(int i = 0; i < nChats; i++) {
    chat_msg_t* m = &chats[i];
    if(m->mine || !m->unread) continue;
    m->unread = false;
    chatChanges++;
    if(m->toAll) continue;
    msg_control(MSG_KIND_READ, m->peer, m->number, 100000);
    msg_control(MSG_KIND_READ, m->peer, m->number, 4000000);
  }
  xSemaphoreGive(lock);
}

// Boats that never sound the alarm, chosen in the web app (until power-off, as on the Heltec)
#define QUIET_MAX 16
static uint32_t quietIds[QUIET_MAX];
static int quietN = 0;
static bool is_quiet(uint32_t id) {
  for(int i = 0; i < quietN; i++) if(quietIds[i] == id) return true;
  return false;
}
void traffic_set_quiet(uint32_t id, bool on) {
  if(!lock || !id) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  if(on && !is_quiet(id) && quietN < QUIET_MAX) quietIds[quietN++] = id;
  if(!on) for(int i = 0; i < quietN; i++) if(quietIds[i] == id) { quietIds[i] = quietIds[--quietN]; break; }
  // At once, not at the next update: the banner and the sound stop now
  for(int i = 0; i < MAX_TARGETS; i++) {
    if(!slots[i].used || slots[i].t.id != id) continue;
    slots[i].t.quiet = is_quiet(id);
    if(slots[i].t.quiet) slots[i].t.alarm = false;
  }
  xSemaphoreGive(lock);
}
int traffic_quiet_list(uint32_t* out, int max) {
  int n = 0;
  if(!lock) return 0;
  xSemaphoreTake(lock, portMAX_DELAY);
  for(int i = 0; i < quietN && n < max; i++) out[n++] = quietIds[i];
  xSemaphoreGive(lock);
  return n;
}

void chat_mark_read(uint32_t peer, bool all) {
  if(!lock) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  for(int i = 0; i < nChats; i++) {
    chat_msg_t* m = &chats[i];
    if(m->mine || !m->unread || m->toAll != all || (!all && m->peer != peer)) continue;
    m->unread = false;
    chatChanges++;
    if(m->toAll) continue;
    msg_control(MSG_KIND_READ, m->peer, m->number, 100000);
    msg_control(MSG_KIND_READ, m->peer, m->number, 4000000);
  }
  xSemaphoreGive(lock);
}

// Distance, bearing, CPA and TCPA, as updateTarget() on the Heltec
static void update_target(slot_t* sl, const nav_state_t* s, float ownHdg, const nav_settings_t* cfg) {
  target_t* t = &sl->t;
  int64_t now = now_us();
  t->cpaValid = false;
  t->alarm = false;
  t->stale = now - t->lastUs > sl->staleUs;
  t->muted = sl->mutedUntil && now < sl->mutedUntil;
  t->quiet = is_quiet(t->id);
  if(!s->gpsFix) return;
  const double KN = 0.514444, D2R = M_PI / 180.0;
  double age = (now - t->lastUs) / 1e6;
  double lat0 = s->lat * D2R;
  double ts = t->sog * KN, tc = t->cog * D2R;
  double rx = (t->lon - s->lon) * 111320.0 * cos(lat0) + (t->stale ? 0 : ts * sin(tc) * age);
  double ry = (t->lat - s->lat) * 110540.0 + (t->stale ? 0 : ts * cos(tc) * age);
  t->distNm = hypot(rx, ry) / 1852.0;
  double brg = atan2(rx, ry) / D2R;
  t->brg = brg < 0 ? brg + 360 : brg;
  if(t->stale) return;
  double os = s->sog >= MOVING_MIN_KN ? s->sog * KN : 0;
  double oc = ownHdg * D2R;
  double vx = ts * sin(tc) - os * sin(oc), vy = ts * cos(tc) - os * cos(oc);
  double v2 = vx * vx + vy * vy;
  if(v2 < 0.06) return;
  double tcpa = -(rx * vx + ry * vy) / v2;
  if(tcpa < 0) return;
  t->cpaValid = true;
  t->tcpaS = tcpa;
  t->cpaNm = hypot(rx + vx * tcpa, ry + vy * tcpa) / 1852.0;
  t->alarm = !t->quiet && (cfg->alarmRangeNm == 0 || t->distNm <= cfg->alarmRangeNm) && t->cpaNm <= settings_alarm_cpa(cfg) &&
             t->tcpaS <= settings_alarm_tcpa_min(cfg) * 60.0;
}

static void traffic_task(void* arg) {
  int64_t nextUpdate = 0;
  for(;;) {
    vTaskDelay(pdMS_TO_TICKS(100));
    int64_t now = now_us();
    nav_state_t s = nav_snapshot();
    nav_settings_t cfg = settings_get();
    float hdg = nav_heading();
    if(txBusy && now - txStartUs > 3000000) txBusy = false;

    xSemaphoreTake(lock, portMAX_DELAY);
    if(now >= nextUpdate) {
      nextUpdate = now + 1000000;
      for(int i = 0; i < MAX_TARGETS; i++) {
        if(!slots[i].used) continue;
        if(now - slots[i].t.lastUs > slots[i].expireUs) { slots[i].used = false; continue; }
        update_target(&slots[i], &s, hdg, &cfg);
      }
    }
    traffic_packet_t out;
    bool haveRelay = false, haveMsg = false;
    uint8_t mbuf[sizeof(msg_packet_t)];
    size_t mlen = 0;
    if(s.modemReady && !txBusy) {
      for(int i = 0; i < MESH_RELAY_SIZE; i++) {
        if(relays[i].used && now >= relays[i].due) { out = relays[i].pkt; relays[i].used = false; haveRelay = true; break; }
      }
      if(!haveRelay) haveMsg = msg_next(mbuf, &mlen);
    }
    xSemaphoreGive(lock);

    if(haveRelay) { send_packet(&out); relayCount++; continue; }
    if(haveMsg) { send_bytes(mbuf, mlen); continue; }
    if(!s.modemReady || txBusy || now < nextOwnTx) continue;
    if(!cfg.share || !s.gpsFix) { nextOwnTx = now + 2000000; continue; }
    bool moving = s.sog >= MOVING_MIN_KN;
    traffic_packet_t p;
    memset(&p, 0, sizeof(p));
    p.magic[0] = 'N'; p.magic[1] = 'P';
    p.version = 1;
    p.ttl = MESH_TTL;
    p.id = s.modemId;
    p.seq = ownSeq++;
    p.flags = 0;  // a boat
    p.lat = (int32_t)lround(s.lat * 1e7);
    p.lon = (int32_t)lround(s.lon * 1e7);
    p.cog = (uint16_t)lround(hdg * 10) % 3600;
    p.sog = moving ? (uint16_t)lround(s.sog * 100) : 0;
    settings_boat_name(p.name);
    send_packet(&p);
    nextOwnTx = now + (moving ? TX_MOVING_US : TX_STOPPED_US) + (esp_random() % 2000000);
  }
}

static int cmp_targets(const void* a, const void* b) {
  const target_t *x = a, *y = b;
  // Sounding alarms first, then the silenced ones: the banner shows the first, so a silenced boat must not
  // hide another one that is still sounding
  int ax = x->alarm ? (x->muted ? 1 : 2) : 0, ay = y->alarm ? (y->muted ? 1 : 2) : 0;
  if(ax != ay) return ax > ay ? -1 : 1;
  if(ax) return x->tcpaS < y->tcpaS ? -1 : (x->tcpaS > y->tcpaS ? 1 : 0);
  return x->distNm < y->distNm ? -1 : (x->distNm > y->distNm ? 1 : 0);
}

int traffic_copy(target_t* out, int max) {
  int n = 0;
  if(!lock) return 0;
  xSemaphoreTake(lock, portMAX_DELAY);
  for(int i = 0; i < MAX_TARGETS && n < max; i++) if(slots[i].used) out[n++] = slots[i].t;
  xSemaphoreGive(lock);
  qsort(out, n, sizeof(target_t), cmp_targets);
  return n;
}

void traffic_mute_alarms(void) {
  int64_t until = now_us() + MUTE_US;
  xSemaphoreTake(lock, portMAX_DELAY);
  for(int i = 0; i < MAX_TARGETS; i++) {
    if(slots[i].used && slots[i].t.alarm) { slots[i].mutedUntil = until; slots[i].t.muted = true; }
  }
  xSemaphoreGive(lock);
}

void traffic_unmute_all(void) {
  if(!lock) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  for(int i = 0; i < MAX_TARGETS; i++) { slots[i].mutedUntil = 0; slots[i].t.muted = false; }
  xSemaphoreGive(lock);
}

void traffic_start(void) {
  lock = xSemaphoreCreateMutex();
  nextOwnTx = now_us() + 5000000 + (esp_random() % 3000000);
  xTaskCreate(traffic_task, "traffic", 6144, NULL, 4, NULL);
}

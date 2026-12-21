// Shared state of Navigate Core Basic P4: written by the modem task, read by the screen and the black box.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"

#define NAV_VERSION "0.11.0-p4"

typedef struct {
  // Modem (Heltec V4 with the Navigate Core modem firmware, on the UART)
  bool modemReady;
  char modemVersion[16];
  uint32_t modemId;
  float loraMhz;
  int64_t modemLastUs;        // esp_timer_get_time() of the last line from the modem, 0 = never
  uint32_t rxPackets, txOk, txErr;
  int lastRssi;
  float lastSnr;
  char modemVia[8];           // "USB", "UART" or "WiFi": where the last line came from
  // GPS (RMC and GGA from the modem)
  bool gpsFix;
  double lat, lon;
  float sog, cog;             // knots, degrees (cog < 0 = unknown)
  int sats;
  float hdop;
  int utcH, utcM, utcS;
  bool utcValid;
  int64_t gpsLastUs;
  // Compass (Giroscopio Esp-Now heard by the Heltec, passed on as IMU lines)
  bool hdgValid;
  float hdg, pitch, roll, rot; // degrees, degrees per minute
  int imuCal;
  int64_t imuLastUs;
  // Storage
  bool sdOk;
  uint32_t boxLines;
} nav_state_t;

extern nav_state_t g_nav;
extern portMUX_TYPE g_navMux;

// A consistent copy of the state
static inline nav_state_t nav_snapshot(void) {
  nav_state_t s;
  portENTER_CRITICAL(&g_navMux);
  s = g_nav;
  portEXIT_CRITICAL(&g_navMux);
  return s;
}

#define NAV_LOCK() portENTER_CRITICAL(&g_navMux)
#define NAV_UNLOCK() portEXIT_CRITICAL(&g_navMux)

// modem.c
void modem_start(void);
void modem_send(const char* text);   // one line to the modem, ending in \n
void modem_wifi_start(void);         // the Heltec over WiFi (UDP 4211): once the network stack runs

// settings.c: kept in flash (NVS)
#define NAV_NAME_LEN 12               // 11 characters + terminator, as in the LoRa packet
typedef struct {
  char name[NAV_NAME_LEN];            // empty = "P4-xxxx" from the node id
  bool share;                         // transmit our position over LoRa
  uint8_t rotation;                   // 0 = portrait, 1 = landscape (screen turned left), 2 = landscape (turned right)
  uint8_t alarmProfile;               // 0 harbour, 1 coastal, 2 open sea, 3 night
  uint8_t alarmRangeNm;               // 0 (no limit), 3, 6, 12
  uint8_t zoom;                       // chart zoom level
  uint8_t brightness;                 // screen, percent
  uint8_t chartUp;                    // 0 north up, 1 course up, 2 heading up
  bool showLora, showAis;             // which boats the chart, the radar and the list show (the alarm sees all)
  uint8_t radarRange;                 // index in RADAR_RANGES
  char wifiSsid[33], wifiPass[65];    // the boat's WiFi (station); empty = off
  char aisHost[40];                   // NMEA over TCP (AIS + GPS), e.g. the QK-A026+: "192.168.1.100"
  uint16_t aisPort;                   // 2000
  bool soundOn;                       // alarm sounds from the speaker
  uint8_t volume;                     // 20..100
  bool useHeltec;                     // the boat's systems in use (Options, ticks): Heltec V4 (LoRa, GPS)...
  bool useCompass;                    // ...the compass/gyro arriving through the Heltec...
  bool useNetGps;                     // ...the GPS from the boat network (router, AIS receiver)...
  bool useAis;                        // ...the AIS receiver
  uint8_t netGpsTcp;                  // boat network GPS: 0 UDP (listening on gpsPort), 1 TCP (connecting to gpsHost:gpsPort)
  char gpsHost[40];                   // NMEA over TCP from a second server (the router's GPS, e.g. "192.168.1.2"), "" = no
  uint16_t gpsPort;
  uint16_t udpPort;                   // NMEA received over UDP (the router's NMEA forwarding), 0 = off
  uint8_t gpsSource;                  // 0 auto (Heltec, else network), 1 Heltec only, 2 network only
  float alarmCpaNm;                   // profile 4 (custom): passing distance...
  uint8_t alarmTcpaMin;               // ...and warning time
  uint8_t webTiles;                   // web app chart: 0 OpenStreetMap online, 1 the microSD, 2 none
  bool webSound;                      // web app: alarm sound on the phone
  char lang[3];                       // web app language: "it" or "en"
} nav_settings_t;
float settings_alarm_cpa(const nav_settings_t* s);     // of the chosen profile, custom included
float settings_alarm_tcpa_min(const nav_settings_t* s);
void settings_load(void);
void sound_start(void);                     // sound.c: speaker alarms
void sound_test(void);
void settings_restore_sd(void);             // after the microSD: settings from the card if the flash was erased
nav_settings_t settings_get(void);
void settings_set(const nav_settings_t* s); // stores and applies
void settings_boat_name(char* out);         // the name sent over LoRa
extern const float ALARM_CPA_NM[4];
extern const uint16_t ALARM_TCPA_MIN[4];

// traffic.c: the other boats from the LoRa packets, our own position packets, mesh relays, collision alarm
#define MAX_TARGETS 60
typedef struct {
  uint32_t id;
  char name[NAV_NAME_LEN];
  uint8_t type;                       // 0 boat, 1 person, 2 object
  bool simulated, relayed, stale;
  bool ais;                           // from AIS (id = MMSI), else a Navigate node over LoRa
  uint8_t shipType;                   // AIS ship type, 0 = unknown
  double lat, lon;
  float cog, sog;
  int64_t lastUs;
  int rssi;
  bool cpaValid, alarm, muted;
  double cpaNm, tcpaS, distNm, brg;
} target_t;
void traffic_start(void);
void traffic_rx(const char* hex, int rssi);      // an RX line from the modem
void traffic_tx_result(bool ok);                 // TXOK / TXERR / BUSY / DUTY from the modem
int traffic_copy(target_t* out, int max);        // the current targets, worst alarm first
void traffic_mute_alarms(void);                  // silence the alarms of the boats now alarming, 10 minutes
void traffic_unmute_all(void);
void traffic_set_quiet(uint32_t id, bool on);    // a boat that never sounds the alarm (until power-off), as on the Heltec
int traffic_quiet_list(uint32_t* out, int max);
uint32_t traffic_relay_count(void);
uint32_t traffic_tx_count(void);
float nav_heading(void);                         // compass heading if fresh, else the last GPS course

#include "lvgl.h"
// Chat over LoRa ('N','M' packets, as nav_messages.h of the Heltec node and the T-Deck), in traffic.c
#define MSG_TEXT_LEN 64
enum { MSG_INCOMING, MSG_PENDING, MSG_SENT, MSG_DELIVERED, MSG_READ, MSG_NO_ANSWER };
typedef struct {
  bool mine, toAll, unread;
  uint32_t peer;                      // the other node (ours to everybody: 0)
  char peerName[NAV_NAME_LEN];
  char text[MSG_TEXT_LEN];
  uint8_t number, status, tries;
  int64_t nextTry, us;
} chat_msg_t;
void chat_send(uint32_t to, const char* toName, const char* text);  // to = 0: everybody
int chat_copy(chat_msg_t* out, int max);                             // oldest first
uint32_t chat_stamp(void);                                           // changes when the list changes
int chat_unread(void);
void chat_mark_all_read(void);                                       // tells the senders "read"
void chat_mark_read(uint32_t peer, bool all);                        // one conversation (all = the messages to everybody)

// tiles.c: chart tiles from the microSD, decoded by the hardware JPEG decoder and kept in PSRAM
void tiles_new_frame(void);
const void* tiles_get(int z, int x, int y);   // an image source (decoded tile or "S:" file path), NULL if none

// route.c: track, man overboard (used only from the LVGL task)
#define TRACK_MAX 4000
typedef struct { float lat, lon; } track_pt_t;
typedef struct { track_pt_t* p; int n, head; uint32_t id, total; } track_t; // ring buffer, head = next free; total = points since the start (web app)
typedef struct { bool active; double lat, lon; int64_t us; } mob_t;
extern track_t g_track;
extern mob_t g_mob;
void route_init(void);
void route_tick(void);
void track_clear(void);
void mob_set(void);
void mob_clear(void);

// plan.c: waypoints and routes, shared with the web app (/sdcard/navigate/userdata.json). Lock around reads.
#define WP_MAX 100
#define RT_MAX 20
#define RT_WPS 40
#define PLAN_JSON_MAX 24576
typedef struct { int id; char name[24]; double lat, lon; } wp_t;
typedef struct { int id; char name[24]; int wps[RT_WPS]; int n; } rt_t;
typedef struct {
  wp_t wps[WP_MAX]; int nWps;
  int dest, nextId;                   // destination waypoint id, 0 = none
  rt_t routes[RT_MAX]; int nRoutes;
  int route, nextRouteId;             // followed route id, 0 = none
  uint32_t version;                   // goes up at every change
} plan_t;
extern plan_t g_plan;
void plan_init(void);
void plan_lock(void);
void plan_unlock(void);
wp_t* plan_wp(int id);
rt_t* plan_rt(int id);
void plan_changed(void);              // after changing g_plan (locked): saves, version + 1
int plan_json(char* buf, size_t n);
bool plan_set_json(const char* text); // the whole document from the web app
int plan_add_wp(const char* name, double lat, double lon);
void plan_delete_wp(int id);
void plan_rename_wp(int id, const char* name);
void plan_go(int id);                 // destination on / off
void plan_follow(int routeId);        // follow / stop
int plan_new_route(const char* name);
void plan_delete_route(int id);
void plan_rename_route(int id, const char* name);
void plan_route_add(int rid, int wp);
void plan_route_remove(int rid, int i);
void plan_route_move(int rid, int i, int d);
double plan_route_nm(const rt_t* r, int from);
void plan_tick(void);
// plan_ui.c: the Waypoint page, the waypoint card on the chart, the name and confirm dialogs
void plan_page_create(lv_obj_t* parent);
void plan_page_refresh(bool force);
void plan_sheet(int wpId);
void plan_ui_reset(void);
bool plan_dialog_open(void);            // card for a waypoint tapped on the chart
void ui_prompt(const char* title, const char* initial, void (*done)(const char* text, void* ctx), void* ctx);
void ui_confirm(const char* question, const char* yes, void (*done)(void* ctx), void* ctx);
void ui_show_chart_at(double lat, double lon);   // ui.c: the chart page, centred there
void chart_center(double lat, double lon);       // chart.c
double nav_dist_nm(double lat1, double lon1, double lat2, double lon2);
double nav_bearing(double lat1, double lon1, double lat2, double lon2);

// wifi.c: the boat's WiFi through the ESP32-C6; NMEA over TCP (client) and UDP (listener)
typedef struct {
  bool started, connected;
  char ip[16];
  uint8_t lastReason;             // why the last attempt failed (wifi_err_reason_t), 0 = none yet
  uint32_t tries;                 // connection attempts since the start
  bool tcpUp, gpsUp;
  uint32_t tcpLines, udpLines, aisMsgs, gpsLines;
  uint32_t netFixes;              // network RMC sentences with a fix
} net_state_t;
void net_start(void);
void net_restart(void);           // after the settings changed
net_state_t net_state(void);
void web_start(void);             // web.c: the page on the boat's network
// ais.c
void ais_feed(const char* sentence);
// traffic.c, for AIS
void traffic_ais_position(uint32_t mmsi, double lat, double lon, float cog, float sog);
void traffic_ais_static(uint32_t mmsi, const char* name, uint8_t shipType);
// nmea.c: from the network; used when the Heltec has no GPS fix (auto) or always (setting)
bool nmea_gps_net(const char* s);           // true = a sentence with a fix
extern const float RADAR_RANGES[7];

// chart.c
lv_obj_t* chart_create(lv_obj_t* parent);
void chart_follow(void);      // back to following the boat (after a MOB)
// radar.c
lv_obj_t* radar_create(lv_obj_t* parent);
void radar_refresh(void);
// compass.c
lv_obj_t* compass_create(lv_obj_t* parent);
void compass_refresh(void);
void chart_refresh(void);
// nmea.c: one sentence ("$GNRMC,..."), checksum checked; updates g_nav (call with the lock NOT held)
bool nmea_checksum_ok(const char* s);
void nmea_gps(const char* s);
void nmea_imu(const char* s);
// ui.c
void ui_start(void);
// blackbox.c
void blackbox_start(void);

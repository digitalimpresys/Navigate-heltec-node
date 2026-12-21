// The boat's WiFi, through the ESP32-C6 on the board (ESP-Hosted over SDIO: the usual esp_wifi calls run on
// the C6). In the boat's network:
//   - TCP client to an NMEA server, the AIS receiver (QK-A026+: port 2000): AIS ships and GPS;
//   - UDP listener (port 10110 by default) for NMEA sent to us, as the Teltonika router's NMEA forwarding does.
// Nothing starts until a network name is set in Options.
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "nav.h"

static const char* TAG = "wifi";
static net_state_t st;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t generation = 1;   // goes up when the settings change: sockets reopen
static bool wifiInit = false;

net_state_t net_state(void) {
  portENTER_CRITICAL(&mux);
  net_state_t s = st;
  portEXIT_CRITICAL(&mux);
  return s;
}

// src: 0 the AIS server (TCP), 1 the GPS server (TCP), 2 UDP
static void dispatch(char* line, int src) {
  size_t n = strlen(line);
  while(n && (line[n - 1] == '\r' || line[n - 1] == '\n' || line[n - 1] == ' ')) line[--n] = '\0';
  // anything before the sentence (a tag block "\s:...*hh\", stray bytes) is skipped
  char* start = line;
  for(size_t i = 0; i < n; i++) if((line[i] == '$' || line[i] == '!') && i + 6 < n) { start = line + i; break; }
  line = start;
  n = strlen(line);
  if(n < 6) return;
  static uint32_t samples[3];
  static int64_t sampleUs[3];
  int64_t now = esp_timer_get_time();
  // a few lines in the log, to see what arrives: the first ones, then one a minute
  if(samples[src] < 4 || now - sampleUs[src] > 60000000) {
    samples[src]++;
    sampleUs[src] = now;
    ESP_LOGI(TAG, "%s: %.90s", src == 0 ? "AIS server" : (src == 1 ? "GPS server" : "UDP"), line);
  }
  portENTER_CRITICAL(&mux);
  if(src == 0) st.tcpLines++; else if(src == 1) st.gpsLines++; else st.udpLines++;
  portEXIT_CRITICAL(&mux);
  if(line[0] == '!') {
    ais_feed(line);
    portENTER_CRITICAL(&mux);
    st.aisMsgs++;
    portEXIT_CRITICAL(&mux);
  } else if(line[0] == '$' && (!strncmp(line + 3, "RMC", 3) || !strncmp(line + 3, "GGA", 3))) {
    if(nmea_gps_net(line) && !strncmp(line + 3, "RMC", 3)) {
      portENTER_CRITICAL(&mux);
      st.netFixes++;
      portEXIT_CRITICAL(&mux);
    }
  }
}

// ---------- WiFi ----------

static void on_event(void* arg, esp_event_base_t base, int32_t id, void* data) {
  if(base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
    portENTER_CRITICAL(&mux);
    st.tries++;
    portEXIT_CRITICAL(&mux);
    esp_wifi_connect();
  } else if(base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
    ESP_LOGI(TAG, "joined the network, waiting for an address (DHCP)");
  } else if(base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    wifi_event_sta_disconnected_t* d = data;
    portENTER_CRITICAL(&mux);
    st.lastReason = d ? d->reason : 0;
    st.tries++;
    portEXIT_CRITICAL(&mux);
    ESP_LOGW(TAG, "not connected (reason %d), trying again", d ? d->reason : -1);
    vTaskDelay(pdMS_TO_TICKS(3000));
    esp_wifi_connect();
  } else if(base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t* e = data;
    ESP_LOGI(TAG, "address event " IPSTR, IP2STR(&e->ip_info.ip));
  } else if(base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
    ESP_LOGW(TAG, "address lost");
  }
}

// The node's own network, as the other Navigate nodes: "Navigate-<name>", password "navigate", 192.168.4.1
#define AP_PASS "navigate"
static void ap_config(wifi_config_t* w) {
  char name[NAV_NAME_LEN];
  settings_boat_name(name);
  memset(w, 0, sizeof(*w));
  int n = snprintf((char*)w->ap.ssid, sizeof(w->ap.ssid), "Navigate-%s", name);
  w->ap.ssid_len = n;
  strcpy((char*)w->ap.password, AP_PASS);
  w->ap.authmode = WIFI_AUTH_WPA2_PSK;
  w->ap.max_connection = 4;
  w->ap.channel = 1;
}

static void sta_config(wifi_config_t* w, const nav_settings_t* cfg) {
  memset(w, 0, sizeof(*w));
  strncpy((char*)w->sta.ssid, cfg->wifiSsid, sizeof(w->sta.ssid));
  strncpy((char*)w->sta.password, cfg->wifiPass, sizeof(w->sta.password));
  // Any security the router offers (WPA, WPA2, WPA3): the password decides
  w->sta.threshold.authmode = WIFI_AUTH_OPEN;
  w->sta.pmf_cfg.capable = true;
  w->sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
  w->sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
  w->sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
}

static void wifi_apply(void) {
  nav_settings_t cfg = settings_get();
  if(!cfg.wifiSsid[0]) return;
  wifi_config_t w;
  sta_config(&w, &cfg);
  esp_wifi_disconnect();
  esp_err_t e = esp_wifi_set_config(WIFI_IF_STA, &w);
  esp_wifi_connect();
  ESP_LOGI(TAG, "boat network \"%s\", password of %d characters: %s", cfg.wifiSsid, (int)strlen(cfg.wifiPass), esp_err_to_name(e));
}

// Once a second: the address straight from the network interface, not only from the events (with the WiFi
// on the C6 some events may not arrive). Every 15 s while not connected: a line in the log, and a new attempt.
static esp_netif_t* staNetif = NULL;
static void watch_task(void* arg) {
  int sec = 0, down = 0;
  for(;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    sec++;
    esp_netif_ip_info_t ip = {0};
    bool have = staNetif && esp_netif_get_ip_info(staNetif, &ip) == ESP_OK && ip.ip.addr != 0;
    portENTER_CRITICAL(&mux);
    bool was = st.connected;
    st.connected = have;
    if(have) snprintf(st.ip, sizeof(st.ip), IPSTR, IP2STR(&ip.ip));
    else st.ip[0] = '\0';
    portEXIT_CRITICAL(&mux);
    if(have && !was) {
      ESP_LOGI(TAG, "connected, address " IPSTR, IP2STR(&ip.ip));
      generation++;
    }
    if(have || !settings_get().wifiSsid[0]) { down = 0; continue; }
    down++;
    if(down % 15 == 0) {
      wifi_ap_record_t ap;
      bool assoc = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
      net_state_t s = net_state();
      ESP_LOGW(TAG, "still not connected after %d s: %s, %lu attempts, last reason %d", down,
               assoc ? "joined the network but no address (DHCP)" : "not joined", (unsigned long)s.tries, s.lastReason);
      if(!assoc) {
        portENTER_CRITICAL(&mux);
        st.tries++;
        portEXIT_CRITICAL(&mux);
        wifi_apply();  // network name and password again, then a new attempt
      }
    }
  }
}

static bool wifi_begin(void) {
  if(wifiInit) return true;
  esp_netif_init();
  esp_event_loop_create_default();
  staNetif = esp_netif_create_default_wifi_sta();
  esp_netif_create_default_wifi_ap();
  wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
  esp_err_t err = esp_wifi_init(&ic);
  if(err != ESP_OK) {
    ESP_LOGE(TAG, "WiFi (ESP32-C6) did not start: %s", esp_err_to_name(err));
    return false;
  }
  esp_wifi_set_storage(WIFI_STORAGE_RAM);  // the settings are ours (NVS + microSD), not the C6's
  esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL);
  esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);
  esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, on_event, NULL);
  nav_settings_t cfg = settings_get();
  esp_wifi_set_mode(cfg.wifiSsid[0] ? WIFI_MODE_APSTA : WIFI_MODE_AP);
  wifi_config_t w;
  ap_config(&w);
  esp_err_t ea = esp_wifi_set_config(WIFI_IF_AP, &w);
  ESP_LOGI(TAG, "own network \"%s\" (password \"" AP_PASS "\"), http://192.168.4.1: %s", (char*)w.ap.ssid, esp_err_to_name(ea));
  if(cfg.wifiSsid[0]) {
    sta_config(&w, &cfg);
    esp_wifi_set_config(WIFI_IF_STA, &w);
  }
  err = esp_wifi_start();
  if(err != ESP_OK) {
    ESP_LOGE(TAG, "WiFi start: %s", esp_err_to_name(err));
    return false;
  }
  wifiInit = true;
  // The C6 may start with network settings of its own: give it ours again, now that it runs
  vTaskDelay(pdMS_TO_TICKS(500));
  ap_config(&w);
  esp_wifi_set_config(WIFI_IF_AP, &w);
  wifi_apply();
  xTaskCreate(watch_task, "wifiwatch", 3072, NULL, 2, NULL);
  web_start();
  modem_wifi_start();  // the Heltec modem 0.5.0 without wires, in the node's own network
  portENTER_CRITICAL(&mux);
  st.started = true;
  portEXIT_CRITICAL(&mux);
  ESP_LOGI(TAG, "WiFi on");
  return true;
}

// ---------- TCP client (AIS receiver) ----------

// arg 0: the AIS receiver (aisHost:aisPort); arg 1: the GPS server (gpsHost:gpsPort, e.g. the router)
static void tcp_task(void* arg) {
  int which = (int)(intptr_t)arg;
  char* buf = malloc(1024);
  char line[200];
  size_t len = 0;
  for(;;) {
    nav_settings_t cfg = settings_get();
    net_state_t s = net_state();
    const char* host = which ? cfg.gpsHost : cfg.aisHost;
    uint16_t portN = which ? cfg.gpsPort : cfg.aisPort;
    bool on = which ? (cfg.useNetGps && cfg.netGpsTcp) : cfg.useAis;
    if(!on || !s.connected || !host[0] || !portN) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    uint32_t gen = generation;
    struct addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_STREAM}, *res = NULL;
    char port[8], h[40];
    snprintf(port, sizeof(port), "%u", portN);
    snprintf(h, sizeof(h), "%s", host);
    if(getaddrinfo(h, port, &hints, &res) != 0 || !res) { vTaskDelay(pdMS_TO_TICKS(5000)); continue; }
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    struct timeval tv = {.tv_sec = 5};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    if(connect(sock, res->ai_addr, res->ai_addrlen) != 0) {
      ESP_LOGW(TAG, "no NMEA server at %s:%s (errno %d)", h, port, errno);
      close(sock);
      freeaddrinfo(res);
      vTaskDelay(pdMS_TO_TICKS(5000));
      continue;
    }
    freeaddrinfo(res);
    ESP_LOGI(TAG, "NMEA server %s:%s connected (%s)", h, port, which ? "GPS" : "AIS");
    portENTER_CRITICAL(&mux);
    if(which) st.gpsUp = true; else st.tcpUp = true;
    portEXIT_CRITICAL(&mux);
    len = 0;
    int quiet = 0;
    while(gen == generation) {
      int n = recv(sock, buf, 1024, 0);
      if(n == 0) break;
      if(n < 0) {
        if(errno == EAGAIN || errno == EWOULDBLOCK) { if(++quiet >= 6) break; continue; }  // 30 s silent: reconnect
        break;
      }
      quiet = 0;
      for(int i = 0; i < n; i++) {
        // a line ends with \n or \r (some devices send only one of them)
        if(buf[i] == '\n' || buf[i] == '\r') { if(len) { line[len] = '\0'; dispatch(line, which); } len = 0; }
        else if(len < sizeof(line) - 1) line[len++] = buf[i];
      }
    }
    close(sock);
    portENTER_CRITICAL(&mux);
    if(which) st.gpsUp = false; else st.tcpUp = false;
    portEXIT_CRITICAL(&mux);
    ESP_LOGW(TAG, "NMEA server %s closed", h);
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

// ---------- UDP listener (router's NMEA forwarding) ----------

static void udp_task(void* arg) {
  static char buf[1500];
  for(;;) {
    nav_settings_t cfg = settings_get();
    net_state_t s = net_state();
    // the boat network GPS over UDP (e.g. the RUT956's NMEA forwarding) on the GPS port
    uint16_t udpPort = cfg.gpsPort;
    if(!cfg.useNetGps || cfg.netGpsTcp || !s.connected || !udpPort) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    uint32_t gen = generation;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(udpPort), .sin_addr.s_addr = htonl(INADDR_ANY)};
    struct timeval tv = {.tv_sec = 2};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    if(bind(sock, (struct sockaddr*)&a, sizeof(a)) != 0) {
      ESP_LOGW(TAG, "UDP port %u busy", udpPort);
      close(sock);
      vTaskDelay(pdMS_TO_TICKS(5000));
      continue;
    }
    ESP_LOGI(TAG, "listening for NMEA on UDP %u", udpPort);
    while(gen == generation) {
      int n = recv(sock, buf, sizeof(buf) - 1, 0);
      if(n <= 0) continue;
      buf[n] = '\0';
      char* save = NULL;
      for(char* l = strtok_r(buf, "\r\n", &save); l; l = strtok_r(NULL, "\r\n", &save)) dispatch(l, 2);
    }
    close(sock);
  }
}

void net_start(void) {
  if(!wifi_begin()) return;  // always: at least the node's own network
  static bool tasks = false;
  if(!tasks) {
    xTaskCreate(tcp_task, "nmea_ais", 6144, (void*)0, 4, NULL);
    xTaskCreate(tcp_task, "nmea_gps", 6144, (void*)1, 4, NULL);
    xTaskCreate(udp_task, "nmea_udp", 6144, NULL, 4, NULL);
    tasks = true;
  }
}

void net_restart(void) {
  nav_settings_t cfg = settings_get();
  if(!wifiInit) { net_start(); return; }
  if(cfg.wifiSsid[0]) { esp_wifi_set_mode(WIFI_MODE_APSTA); wifi_apply(); }
  else { esp_wifi_disconnect(); esp_wifi_set_mode(WIFI_MODE_AP); }
  generation++;
}

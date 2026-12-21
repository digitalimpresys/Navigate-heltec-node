// Navigate Core Basic for the Waveshare ESP32-P4-Module-DEV-KIT and the 10.1-DSI-TOUCH-A screen.
//
// First step (0.1): screen and touch, microSD (black box), the Heltec V4 modem on a UART:
//   - LoRa: every packet on the boats' channel (RX lines), counted with its signal strength;
//   - GPS: the RMC and GGA sentences of the Heltec's GPS module (GPS lines);
//   - compass: the Giroscopio Esp-Now heard by the Heltec over ESP-NOW (IMU lines).
// The P4 itself has no radio for LoRa and its ESP32-C6 does not do ESP-NOW through ESP-Hosted, hence the
// Heltec. WiFi (through the C6) for the web app comes in a later step.
#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "nav.h"

static const char* TAG = "navigate";

nav_state_t g_nav = { .cog = -1 };
portMUX_TYPE g_navMux = portMUX_INITIALIZER_UNLOCKED;

void app_main(void) {
  esp_err_t err = nvs_flash_init();
  if(err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
  ESP_LOGI(TAG, "Navigate Core Basic P4 %s", NAV_VERSION);
  settings_load();
  traffic_start();  // before the screen: the chart asks for the boats as soon as it is built
  blackbox_start();
  settings_restore_sd();  // the copy on the card, if an installation erased the flash
  route_init();     // after the microSD: route and track from the card
  ui_start();
  sound_start();
  modem_start();
  net_start();      // the boat's WiFi, if a network is set in Options
}

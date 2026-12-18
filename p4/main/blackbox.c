// Black box on the microSD: one line every 10 s while the GPS has a fix, in /sdcard/navigate/box.csv
// (UTC time, latitude, longitude, speed, course, heading, heel). Without a card the node works the same.
#include <stdio.h>
#include <sys/stat.h>
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "nav.h"

#define BOX_DIR BSP_SD_MOUNT_POINT "/navigate"
#define BOX_FILE BOX_DIR "/box.csv"

static const char* TAG = "box";

static void box_task(void* arg) {
  for(;;) {
    vTaskDelay(pdMS_TO_TICKS(10000));
    nav_state_t s = nav_snapshot();
    if(!s.sdOk || !s.gpsFix) continue;
    FILE* f = fopen(BOX_FILE, "a");
    if(!f) {
      ESP_LOGW(TAG, "cannot open %s", BOX_FILE);
      continue;
    }
    char hdg[12] = "";
    if(s.hdgValid) snprintf(hdg, sizeof(hdg), "%.1f", s.hdg);
    fprintf(f, "%02d:%02d:%02d,%.6f,%.6f,%.1f,%.1f,%s,%.1f\n", s.utcH, s.utcM, s.utcS, s.lat, s.lon, s.sog,
            s.cog, hdg, s.roll);
    fclose(f);
    NAV_LOCK(); g_nav.boxLines++; NAV_UNLOCK();
  }
}

void blackbox_start(void) {
  esp_err_t err = bsp_sdcard_mount();
  if(err != ESP_OK) {
    ESP_LOGW(TAG, "no microSD (%s): black box off", esp_err_to_name(err));
    return;
  }
  mkdir(BOX_DIR, 0777);
  struct stat st;
  if(stat(BOX_FILE, &st) != 0) {
    FILE* f = fopen(BOX_FILE, "w");
    if(f) { fputs("utc,lat,lon,sog_kn,cog,hdg,roll\n", f); fclose(f); }
  }
  NAV_LOCK(); g_nav.sdOk = true; NAV_UNLOCK();
  ESP_LOGI(TAG, "microSD mounted, black box in %s", BOX_FILE);
  xTaskCreate(box_task, "box", 4096, NULL, 2, NULL);
}

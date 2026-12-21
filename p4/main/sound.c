// Alarm sounds from the speaker of the ESP32-P4-Module-DEV-KIT (ES8311 codec, amplifier on GPIO53), through the BSP.
//   Collision alarm: two tones, high-low, every 1.5 s while a boat is alarming and not silenced ("Tacita").
//   Man overboard:   three fast high beeps every 2 s for the first minute, then every 15 s while the MOB is set.
//   New message:     a short two-note chime, once.
// Options: sound on / off and volume (settings soundOn, volume); "Prova" plays the alarm once.
// The tones are made here (sine with soft edges), no sound files.
#include <math.h>
#include <string.h>
#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nav.h"

static const char* TAG = "sound";
#define RATE 22050
static esp_codec_dev_handle_t spk = NULL;
static QueueHandle_t q = NULL;
static int16_t* buf = NULL;  // one tone at a time, up to 0.5 s

// A tone: frequency, length; soft start and end (no clicks)
static void tone(float hz, int ms, int vol) {
  int n = RATE * ms / 1000;
  if(n > RATE / 2) n = RATE / 2;
  int edge = RATE / 200;  // 5 ms
  float amp = 9000.0f;
  for(int i = 0; i < n; i++) {
    float e = 1.0f;
    if(i < edge) e = (float)i / edge;
    else if(n - i < edge) e = (float)(n - i) / edge;
    // a little of the octave above makes the beep easier to hear on a small speaker
    float t = (float)i / RATE;
    buf[i] = (int16_t)(amp * e * (0.8f * sinf(2 * (float)M_PI * hz * t) + 0.2f * sinf(4 * (float)M_PI * hz * t)));
  }
  esp_codec_dev_set_out_vol(spk, vol);
  esp_codec_dev_write(spk, buf, n * sizeof(int16_t));
}

static void silence(int ms) {
  int n = RATE * ms / 1000;
  if(n > RATE / 2) n = RATE / 2;
  memset(buf, 0, n * sizeof(int16_t));
  esp_codec_dev_write(spk, buf, n * sizeof(int16_t));
}

enum { S_ALARM, S_MOB, S_MSG };

static void play(int what, int vol) {
  switch(what) {
    case S_ALARM:
      tone(1400, 260, vol); silence(40);
      tone(900, 260, vol); silence(40);
      tone(1400, 260, vol); silence(40);
      tone(900, 260, vol);
      break;
    case S_MOB:
      for(int i = 0; i < 3; i++) { tone(2000, 140, vol); silence(90); }
      break;
    case S_MSG:
      tone(880, 110, vol); silence(30);
      tone(1320, 180, vol);
      break;
  }
  silence(60);  // the amplifier settles without a pop
}

void sound_test(void) {
  if(q) { int w = S_ALARM; xQueueSend(q, &w, 0); }
}

static void sound_task(void* arg) {
  int64_t lastAlarm = 0, lastMob = 0, mobSince = 0;
  uint32_t lastUnread = (uint32_t)chat_unread();
  static target_t t[MAX_TARGETS];
  for(;;) {
    int w;
    nav_settings_t c = settings_get();
    int vol = c.volume;
    if(xQueueReceive(q, &w, pdMS_TO_TICKS(200)) == pdTRUE) {  // "Prova" in Options: even with sound off
      play(w, vol < 20 ? 60 : vol);
      continue;
    }
    if(!c.soundOn) continue;
    int64_t now = esp_timer_get_time();
    // Man overboard first
    bool mob = g_mob.active;
    if(mob && !mobSince) mobSince = now;
    if(!mob) mobSince = 0;
    if(mob) {
      int64_t every = now - mobSince < 60000000 ? 2000000 : 15000000;
      if(now - lastMob >= every) { lastMob = now; play(S_MOB, vol); continue; }
    }
    // Collision alarm, not silenced
    int n = traffic_copy(t, MAX_TARGETS);
    bool alarm = false;
    for(int i = 0; i < n && !alarm; i++) alarm = t[i].alarm && !t[i].muted;
    if(alarm && now - lastAlarm >= 1500000) { lastAlarm = now; play(S_ALARM, vol); continue; }
    // A new message
    uint32_t unread = (uint32_t)chat_unread();
    if(unread > lastUnread) play(S_MSG, vol);
    lastUnread = unread;
  }
}

void sound_start(void) {
  buf = heap_caps_malloc(RATE / 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM);
  spk = bsp_audio_codec_speaker_init();
  if(!spk || !buf) {
    ESP_LOGE(TAG, "speaker not available");
    return;
  }
  esp_codec_dev_sample_info_t fs = {.sample_rate = RATE, .channel = 1, .bits_per_sample = 16};
  if(esp_codec_dev_open(spk, &fs) != ESP_CODEC_DEV_OK) {
    ESP_LOGE(TAG, "speaker did not open");
    spk = NULL;
    return;
  }
  q = xQueueCreate(4, sizeof(int));
  xTaskCreate(sound_task, "sound", 4096, NULL, 3, NULL);
  ESP_LOGI(TAG, "speaker ready");
}

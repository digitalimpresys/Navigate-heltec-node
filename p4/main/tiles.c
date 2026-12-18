// Chart tiles decoded by the ESP32-P4's hardware JPEG decoder into RGB565 images kept in PSRAM, so a tile is
// read and decoded once (a few milliseconds) and then only copied on the screen. LVGL's own software decoder
// decoded every visible tile again at every redraw: slow, and the touch had no time left.
#include <stdio.h>
#include <string.h>
#include "driver/jpeg_decode.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "nav.h"

#define CACHE 80
#define TILE_PX 256
#define IN_MAX (192 * 1024)

typedef struct {
  int z, x, y;
  bool used, missing, soft;   // soft: the hardware decoder refused it, LVGL decodes it from the file
  uint32_t stamp;
  uint8_t* px;
  size_t pxSize;
  lv_image_dsc_t dsc;
  char path[72];
} tile_t;

static const char* TAG = "tiles";
static tile_t cache[CACHE];
static jpeg_decoder_handle_t dec;
static uint8_t* inbuf;
static size_t inCap;
static uint32_t frame = 1;
static bool ready = false;

static bool tiles_init(void) {
  if(ready) return true;
  jpeg_decode_engine_cfg_t ecfg = {.intr_priority = 0, .timeout_ms = 200};
  if(jpeg_new_decoder_engine(&ecfg, &dec) != ESP_OK) {
    ESP_LOGE(TAG, "hardware JPEG decoder did not start");
    return false;
  }
  jpeg_decode_memory_alloc_cfg_t in = {.buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER};
  inbuf = jpeg_alloc_decoder_mem(IN_MAX, &in, &inCap);
  if(!inbuf) {
    ESP_LOGE(TAG, "no memory for the JPEG input");
    return false;
  }
  ready = true;
  return true;
}

void tiles_new_frame(void) { frame++; }

// The tile to reuse: a free one, else the one unused for the longest time and not in the current view
static tile_t* victim(void) {
  tile_t* best = NULL;
  for(int i = 0; i < CACHE; i++) {
    if(!cache[i].used) return &cache[i];
    if(cache[i].stamp == frame) continue;
    if(!best || cache[i].stamp < best->stamp) best = &cache[i];
  }
  return best;
}

static int logged = 0;
#define FAIL(...) do { if(logged++ < 20) ESP_LOGW(TAG, __VA_ARGS__); } while(0)

// 0 = no file, 1 = decoded, 2 = the file is there but the hardware decoder cannot do it
static int decode(tile_t* t, const char* path) {
  FILE* f = fopen(path, "rb");
  if(!f) return 0;
  size_t n = fread(inbuf, 1, inCap, f);
  fclose(f);
  if(n == 0 || n >= inCap) { FAIL("%s: %u bytes", path, (unsigned)n); return 2; }
  jpeg_decode_picture_info_t info;
  esp_err_t err = jpeg_decoder_get_info(inbuf, n, &info);
  if(err != ESP_OK || info.width == 0 || info.height == 0 || info.width > 512 || info.height > 512) {
    FAIL("%s: not for the hardware decoder (%s, %ux%u, starts %02X %02X %02X %02X)", path, esp_err_to_name(err),
         (unsigned)info.width, (unsigned)info.height, inbuf[0], inbuf[1], inbuf[2], inbuf[3]);
    return 2;
  }
  // The decoder writes whole 16 x 16 blocks
  uint32_t w = (info.width + 15) & ~15u, h = (info.height + 15) & ~15u;
  size_t need = w * h * 2;
  if(!t->px || t->pxSize < need) {
    if(t->px) free(t->px);
    jpeg_decode_memory_alloc_cfg_t out = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    size_t got = 0;
    t->px = jpeg_alloc_decoder_mem(need, &out, &got);
    t->pxSize = t->px ? got : 0;
    if(!t->px) { FAIL("no memory for a tile"); return 2; }
  }
  jpeg_decode_cfg_t cfg = {
    .output_format = JPEG_DECODE_OUT_FORMAT_RGB565,
    .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,  // little endian, as LVGL's RGB565
    .conv_std = JPEG_YUV_RGB_CONV_STD_BT601,
  };
  uint32_t outSize = 0;
  err = jpeg_decoder_process(dec, &cfg, inbuf, n, t->px, t->pxSize, &outSize);
  if(err != ESP_OK) { FAIL("%s: hardware decoding failed (%s, %ux%u)", path, esp_err_to_name(err), (unsigned)info.width, (unsigned)info.height); return 2; }
  memset(&t->dsc, 0, sizeof(t->dsc));
  t->dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
  t->dsc.header.cf = LV_COLOR_FORMAT_RGB565;
  t->dsc.header.w = w;
  t->dsc.header.h = h;
  t->dsc.header.stride = w * 2;
  t->dsc.data_size = w * h * 2;
  t->dsc.data = t->px;
  if(logged < 3) { ESP_LOGI(TAG, "%s decoded by the hardware, %ux%u", path, (unsigned)w, (unsigned)h); logged++; }
  return 1;
}

const void* tiles_get(int z, int x, int y) {
  for(int i = 0; i < CACHE; i++) {
    tile_t* t = &cache[i];
    if(t->used && t->z == z && t->x == x && t->y == y) {
      t->stamp = frame;
      if(t->missing) return NULL;
      return t->soft ? (const void*)t->path : (const void*)&t->dsc;
    }
  }
  if(!tiles_init()) return NULL;
  tile_t* t = victim();
  if(!t) return NULL;  // all in view: should not happen with 48
  if(t->used && !t->missing && !t->soft) lv_image_cache_drop(&t->dsc);
  if(t->used && t->soft) lv_image_cache_drop(t->path);
  t->used = true;
  t->z = z; t->x = x; t->y = y;
  t->stamp = frame;
  char path[64];
  snprintf(path, sizeof(path), "/sdcard/tiles/%d/%d/%d.jpg", z, x, y);
  int r = decode(t, path);
  t->missing = r == 0;
  t->soft = r == 2;
  if(t->soft) snprintf(t->path, sizeof(t->path), "S:%s", path);
  if(t->missing) return NULL;
  return t->soft ? (const void*)t->path : (const void*)&t->dsc;
}

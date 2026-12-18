// The chart: tiles from the microSD (/sdcard/tiles/z/x/y.jpg, 256 x 256, the same card as the Heltec node and
// the T-Deck), our boat and the boats heard over LoRa. Drag to move (the chart stops following the boat),
// + and - to zoom, the target button to follow the boat again.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "nav.h"

#define TILE 256
#define SLOTS 64
#define ZOOM_MIN 3
#define ZOOM_MAX 18

typedef struct { lv_obj_t* img; int z, x, y; bool shown; } tile_slot_t;

static lv_obj_t *map, *overlay, *lblZoom, *lblInfo, *lblNoChart, *btnFollow;
static tile_slot_t slots[SLOTS];
static int zoom = 12;
static double cx, cy;           // world pixel of the centre of the view, at the current zoom
static bool follow = true, centred = false;
static target_t targets[MAX_TARGETS];
static int nTargets = 0;

static double world_size(int z) { return (double)TILE * (double)(1u << z); }

static void to_world(double lat, double lon, int z, double* x, double* y) {
  double n = world_size(z), r = lat * M_PI / 180.0;
  *x = (lon + 180.0) / 360.0 * n;
  *y = (1.0 - asinh(tan(r)) / M_PI) / 2.0 * n;
}

static void tile_set(tile_slot_t* s, int z, int x, int y) {
  if(s->shown && s->z == z && s->x == x && s->y == y) return;
  char path[64];
  snprintf(path, sizeof(path), "/sdcard/tiles/%d/%d/%d.jpg", z, x, y);
  struct stat st;
  s->z = z; s->x = x; s->y = y;
  if(stat(path, &st) != 0) {
    s->shown = false;
    lv_obj_add_flag(s->img, LV_OBJ_FLAG_HIDDEN);
    return;
  }
  char src[68];
  snprintf(src, sizeof(src), "S:%s", path);
  lv_image_set_src(s->img, src);
  lv_obj_clear_flag(s->img, LV_OBJ_FLAG_HIDDEN);
  s->shown = true;
}

static void layout(void) {
  int w = lv_obj_get_width(map), h = lv_obj_get_height(map);
  if(w <= 0 || h <= 0) {
    lv_obj_update_layout(map);
    w = lv_obj_get_width(map);
    h = lv_obj_get_height(map);
    if(w <= 0 || h <= 0) return;
  }
  double left = cx - w / 2.0, top = cy - h / 2.0;
  int tx0 = (int)floor(left / TILE), ty0 = (int)floor(top / TILE);
  int tx1 = (int)floor((left + w - 1) / TILE), ty1 = (int)floor((top + h - 1) / TILE);
  int n = 1 << zoom, used = 0, found = 0;
  for(int ty = ty0; ty <= ty1; ty++) {
    for(int tx = tx0; tx <= tx1 && used < SLOTS; tx++) {
      tile_slot_t* s = &slots[used++];
      if(ty < 0 || ty >= n) { s->shown = false; lv_obj_add_flag(s->img, LV_OBJ_FLAG_HIDDEN); continue; }
      int wx = ((tx % n) + n) % n;
      tile_set(s, zoom, wx, ty);
      if(s->shown) {
        found++;
        lv_obj_set_pos(s->img, (int32_t)lround(tx * TILE - left), (int32_t)lround(ty * TILE - top));
      }
    }
  }
  for(int i = used; i < SLOTS; i++) { slots[i].shown = false; lv_obj_add_flag(slots[i].img, LV_OBJ_FLAG_HIDDEN); }
  if(found) lv_obj_add_flag(lblNoChart, LV_OBJ_FLAG_HIDDEN);
  else lv_obj_clear_flag(lblNoChart, LV_OBJ_FLAG_HIDDEN);
  lv_label_set_text_fmt(lblZoom, "%d", zoom);
  lv_obj_invalidate(overlay);
}

// A boat symbol: a pointed shape along the course, at screen point (x, y)
static void draw_boat(lv_layer_t* layer, float x, float y, float course, float size, lv_color_t color) {
  float a = course * (float)M_PI / 180.0f, s = sinf(a), c = cosf(a);
  lv_draw_triangle_dsc_t d;
  lv_draw_triangle_dsc_init(&d);
  d.bg_color = color;
  d.bg_opa = LV_OPA_COVER;
  // tip ahead, two corners behind
  d.p[0].x = x + s * size;          d.p[0].y = y - c * size;
  d.p[1].x = x - s * size * 0.6f + c * size * 0.55f; d.p[1].y = y + c * size * 0.6f + s * size * 0.55f;
  d.p[2].x = x - s * size * 0.6f - c * size * 0.55f; d.p[2].y = y + c * size * 0.6f - s * size * 0.55f;
  lv_draw_triangle(layer, &d);
}

static void draw_line(lv_layer_t* layer, float x1, float y1, float x2, float y2, lv_color_t color, int width) {
  lv_draw_line_dsc_t l;
  lv_draw_line_dsc_init(&l);
  l.color = color;
  l.width = width;
  l.round_start = 1;
  l.round_end = 1;
  l.p1.x = x1; l.p1.y = y1;
  l.p2.x = x2; l.p2.y = y2;
  lv_draw_line(layer, &l);
}

static void draw_text(lv_layer_t* layer, float x, float y, const char* text, lv_color_t color) {
  lv_draw_label_dsc_t d;
  lv_draw_label_dsc_init(&d);
  d.color = color;
  d.font = &lv_font_montserrat_20;
  d.text = text;
  lv_area_t a = {(int32_t)x, (int32_t)y, (int32_t)x + 220, (int32_t)y + 26};
  lv_draw_label(layer, &d, &a);
}

static void overlay_draw(lv_event_t* e) {
  lv_layer_t* layer = lv_event_get_layer(e);
  lv_area_t area;
  lv_obj_get_coords(overlay, &area);
  int w = lv_area_get_width(&area), h = lv_area_get_height(&area);
  double left = cx - w / 2.0, top = cy - h / 2.0;
  nav_state_t s = nav_snapshot();
  // Other boats
  for(int i = 0; i < nTargets; i++) {
    const target_t* t = &targets[i];
    double wx, wy;
    to_world(t->lat, t->lon, zoom, &wx, &wy);
    float x = area.x1 + (float)(wx - left), y = area.y1 + (float)(wy - top);
    if(x < area.x1 - 40 || x > area.x2 + 40 || y < area.y1 - 40 || y > area.y2 + 40) continue;
    lv_color_t col = t->alarm && !t->muted ? lv_color_hex(0xE53935) : (t->stale ? lv_color_hex(0x8A97A6) : lv_color_hex(0xF08C00));
    if(t->sog > 0.5f && !t->stale) {
      float a = t->cog * (float)M_PI / 180.0f, len = 30 + t->sog * 4;
      draw_line(layer, x, y, x + sinf(a) * len, y - cosf(a) * len, col, 3);
    }
    draw_boat(layer, x, y, t->cog, 16, col);
    draw_text(layer, x + 18, y - 10, t->name, lv_color_hex(0x10202E));
  }
  // Our boat, with a line along the heading
  if(s.gpsFix) {
    double wx, wy;
    to_world(s.lat, s.lon, zoom, &wx, &wy);
    float x = area.x1 + (float)(wx - left), y = area.y1 + (float)(wy - top);
    float hdg = nav_heading(), a = hdg * (float)M_PI / 180.0f;
    draw_line(layer, x, y, x + sinf(a) * 90, y - cosf(a) * 90, lv_color_hex(0x0B1622), 3);
    draw_boat(layer, x, y, hdg, 22, lv_color_hex(0x0B1622));
    draw_boat(layer, x, y, hdg, 14, lv_color_hex(0x2ECC71));
  }
}

static void set_follow(bool on) {
  follow = on;
  lv_obj_set_style_bg_color(btnFollow, lv_color_hex(on ? 0x2ECC71 : 0x13263A), 0);
}

static void map_drag(lv_event_t* e) {
  lv_indev_t* indev = lv_indev_active();
  if(!indev) return;
  lv_point_t v;
  lv_indev_get_vect(indev, &v);
  if(!v.x && !v.y) return;
  cx -= v.x;
  cy -= v.y;
  if(follow) set_follow(false);
  layout();
}

static void zoom_to(int z) {
  if(z < ZOOM_MIN || z > ZOOM_MAX || z == zoom) return;
  double f = pow(2.0, z - zoom);
  cx *= f;
  cy *= f;
  zoom = z;
  nav_settings_t st = settings_get();
  st.zoom = z;
  settings_set(&st);
  layout();
}

static void btn_plus(lv_event_t* e) { zoom_to(zoom + 1); }
static void btn_minus(lv_event_t* e) { zoom_to(zoom - 1); }
static void btn_follow(lv_event_t* e) { set_follow(true); chart_refresh(); }

static lv_obj_t* map_button(lv_obj_t* parent, const char* sym, lv_event_cb_t cb) {
  lv_obj_t* b = lv_button_create(parent);
  lv_obj_set_size(b, 84, 84);
  lv_obj_set_style_radius(b, 42, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(0x13263A), 0);
  lv_obj_set_style_bg_opa(b, LV_OPA_90, 0);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t* l = lv_label_create(b);
  lv_label_set_text(l, sym);
  lv_obj_set_style_text_font(l, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(l, lv_color_hex(0xE8F1F8), 0);
  lv_obj_center(l);
  return b;
}

lv_obj_t* chart_create(lv_obj_t* parent) {
  nav_settings_t st = settings_get();
  zoom = st.zoom;
  centred = false;
  map = lv_obj_create(parent);
  lv_obj_remove_style_all(map);
  lv_obj_set_size(map, LV_PCT(100), LV_PCT(100));
  lv_obj_set_style_bg_color(map, lv_color_hex(0xAAD3DF), 0);  // sea
  lv_obj_set_style_bg_opa(map, LV_OPA_COVER, 0);
  lv_obj_set_style_clip_corner(map, true, 0);
  lv_obj_clear_flag(map, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(map, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(map, map_drag, LV_EVENT_PRESSING, NULL);
  for(int i = 0; i < SLOTS; i++) {
    slots[i].img = lv_image_create(map);
    slots[i].shown = false;
    slots[i].z = -1;
    lv_obj_add_flag(slots[i].img, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(slots[i].img, LV_OBJ_FLAG_CLICKABLE);
  }
  overlay = lv_obj_create(map);
  lv_obj_remove_style_all(overlay);
  lv_obj_set_size(overlay, LV_PCT(100), LV_PCT(100));
  lv_obj_clear_flag(overlay, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(overlay, overlay_draw, LV_EVENT_DRAW_MAIN, NULL);

  lblNoChart = lv_label_create(map);
  lv_label_set_text(lblNoChart, "Nessuna carta sulla microSD per questa zona e questo zoom\n(/tiles/z/x/y.jpg)");
  lv_obj_set_style_text_align(lblNoChart, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_color(lblNoChart, lv_color_hex(0x10202E), 0);
  lv_obj_set_style_text_font(lblNoChart, &lv_font_montserrat_20, 0);
  lv_obj_align(lblNoChart, LV_ALIGN_BOTTOM_MID, 0, -24);

  // Speed, course and heading, top left
  lblInfo = lv_label_create(map);
  lv_obj_set_style_bg_color(lblInfo, lv_color_hex(0x0B1622), 0);
  lv_obj_set_style_bg_opa(lblInfo, LV_OPA_80, 0);
  lv_obj_set_style_text_color(lblInfo, lv_color_hex(0xE8F1F8), 0);
  lv_obj_set_style_text_font(lblInfo, &lv_font_montserrat_28, 0);
  lv_obj_set_style_pad_all(lblInfo, 12, 0);
  lv_obj_set_style_radius(lblInfo, 12, 0);
  lv_obj_align(lblInfo, LV_ALIGN_TOP_LEFT, 12, 12);
  lv_label_set_text(lblInfo, "");

  // Buttons, right
  lv_obj_t* col = lv_obj_create(map);
  lv_obj_remove_style_all(col);
  lv_obj_set_size(col, 84, LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(col, 14, 0);
  lv_obj_align(col, LV_ALIGN_TOP_RIGHT, -12, 12);
  btnFollow = map_button(col, LV_SYMBOL_GPS, btn_follow);
  map_button(col, LV_SYMBOL_PLUS, btn_plus);
  lblZoom = lv_label_create(col);
  lv_obj_set_width(lblZoom, 84);
  lv_obj_set_style_text_align(lblZoom, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_font(lblZoom, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(lblZoom, lv_color_hex(0x0B1622), 0);
  map_button(col, LV_SYMBOL_MINUS, btn_minus);
  set_follow(true);

  // Start on the boat if known, else on the northern Adriatic
  nav_state_t s = nav_snapshot();
  to_world(s.gpsFix ? s.lat : 45.45, s.gpsFix ? s.lon : 12.15, zoom, &cx, &cy);
  centred = s.gpsFix;
  return map;
}

// Once a second from the screen: follow the boat, take the latest targets, redraw
void chart_refresh(void) {
  if(!map) return;
  nav_state_t s = nav_snapshot();
  if(s.gpsFix && (follow || !centred)) {
    to_world(s.lat, s.lon, zoom, &cx, &cy);
    centred = true;
  }
  nTargets = traffic_copy(targets, MAX_TARGETS);
  char b[96];
  if(s.gpsFix) snprintf(b, sizeof(b), "%.1f kn  %03d°", s.sog, (int)lroundf(nav_heading()) % 360);
  else snprintf(b, sizeof(b), "GPS senza fix");
  lv_label_set_text(lblInfo, b);
  layout();
}

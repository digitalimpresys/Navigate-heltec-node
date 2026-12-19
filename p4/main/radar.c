// The radar page: our boat in the middle, north up, range rings, and the boats around: the Navigate nodes over
// LoRa (orange) and the AIS ships (blue), each with its course vector (6 minutes ahead). LoRa and AIS buttons
// show or hide each group (the collision alarm keeps seeing all of them); + closer, - farther.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "nav.h"

#define C_LORA 0xF08C00
#define C_AIS 0x3B82F6
#define C_ALARM 0xE53935

static lv_obj_t *scope, *lblRange, *btnLora, *btnAis;
static target_t tg[MAX_TARGETS];
static int nTg = 0;

static void line(lv_layer_t* layer, float x1, float y1, float x2, float y2, lv_color_t c, int w) {
  lv_draw_line_dsc_t d;
  lv_draw_line_dsc_init(&d);
  d.color = c;
  d.width = w;
  d.round_start = d.round_end = 1;
  d.p1.x = x1; d.p1.y = y1; d.p2.x = x2; d.p2.y = y2;
  lv_draw_line(layer, &d);
}

static void ring(lv_layer_t* layer, float cx, float cy, float r, lv_color_t c, int w) {
  lv_draw_arc_dsc_t a;
  lv_draw_arc_dsc_init(&a);
  a.center.x = cx; a.center.y = cy;
  a.radius = r;
  a.width = w;
  a.start_angle = 0; a.end_angle = 360;
  a.color = c;
  lv_draw_arc(layer, &a);
}

static void label(lv_layer_t* layer, float x, float y, const char* t, lv_color_t c) {
  lv_draw_label_dsc_t d;
  lv_draw_label_dsc_init(&d);
  d.color = c;
  d.font = &lv_font_montserrat_16;
  d.text = t;
  lv_area_t a = {(int32_t)x, (int32_t)y, (int32_t)x + 200, (int32_t)y + 20};
  lv_draw_label(layer, &d, &a);
}

static void boat(lv_layer_t* layer, float x, float y, float course, float size, lv_color_t c) {
  float a = course * (float)M_PI / 180.0f, s = sinf(a), k = cosf(a);
  lv_draw_triangle_dsc_t d;
  lv_draw_triangle_dsc_init(&d);
  d.bg_color = c;
  d.bg_opa = LV_OPA_COVER;
  d.p[0].x = x + s * size;                         d.p[0].y = y - k * size;
  d.p[1].x = x - s * size * 0.6f + k * size * 0.55f; d.p[1].y = y + k * size * 0.6f + s * size * 0.55f;
  d.p[2].x = x - s * size * 0.6f - k * size * 0.55f; d.p[2].y = y + k * size * 0.6f - s * size * 0.55f;
  lv_draw_triangle(layer, &d);
}

static void scope_draw(lv_event_t* e) {
  lv_layer_t* layer = lv_event_get_layer(e);
  lv_area_t a;
  lv_obj_get_coords(scope, &a);
  float w = lv_area_get_width(&a), h = lv_area_get_height(&a);
  float cx = a.x1 + w / 2, cy = a.y1 + h / 2, R = fminf(w, h) / 2 - 30;
  nav_settings_t cfg = settings_get();
  float range = RADAR_RANGES[cfg.radarRange % 7];
  lv_color_t grid = lv_color_hex(0x24415E), dim = lv_color_hex(0x7F97AD);

  // Rings, every quarter of the range, and the cross
  for(int i = 1; i <= 4; i++) {
    ring(layer, cx, cy, R * i / 4, grid, i == 4 ? 3 : 2);
    char t[16];
    float d = range * i / 4;
    snprintf(t, sizeof(t), d < 1 ? "%.2f" : "%.1f", d);
    label(layer, cx + 4, cy - R * i / 4 - 20, t, dim);
  }
  line(layer, cx - R, cy, cx + R, cy, grid, 1);
  line(layer, cx, cy - R, cx, cy + R, grid, 1);
  label(layer, cx - 6, cy - R - 26, "N", lv_color_hex(C_ALARM));

  nav_state_t s = nav_snapshot();
  if(!s.gpsFix) {
    label(layer, cx - 60, cy + 30, "GPS senza fix", dim);
    return;
  }
  float scale = R / range;  // pixels per nautical mile
  // Our boat and heading
  float hdg = nav_heading(), ha = hdg * (float)M_PI / 180.0f;
  line(layer, cx, cy, cx + sinf(ha) * R, cy - cosf(ha) * R, lv_color_hex(0x2ECC71), 2);
  boat(layer, cx, cy, hdg, 16, lv_color_hex(0x2ECC71));
  if(s.sog >= 0.5f && s.cog >= 0) {
    float ca = s.cog * (float)M_PI / 180.0f, len = s.sog * 0.1f * scale;  // 6 minutes
    line(layer, cx, cy, cx + sinf(ca) * len, cy - cosf(ca) * len, lv_color_hex(0xE8F1F8), 3);
  }

  for(int i = 0; i < nTg; i++) {
    const target_t* t = &tg[i];
    if(t->ais ? !cfg.showAis : !cfg.showLora) continue;
    if(t->distNm > range * 1.05) continue;
    float b = t->brg * (float)M_PI / 180.0f;
    float x = cx + sinf(b) * t->distNm * scale, y = cy - cosf(b) * t->distNm * scale;
    lv_color_t c = t->alarm && !t->muted ? lv_color_hex(C_ALARM) : (t->stale ? dim : lv_color_hex(t->ais ? C_AIS : C_LORA));
    if(t->sog >= 0.5f && !t->stale) {
      float ca = t->cog * (float)M_PI / 180.0f, len = t->sog * 0.1f * scale;
      line(layer, x, y, x + sinf(ca) * len, y - cosf(ca) * len, c, 3);
    }
    boat(layer, x, y, t->cog, t->ais ? 14 : 12, c);
    label(layer, x + 14, y - 8, t->name, lv_color_hex(0xE8F1F8));
  }
}

static void update_buttons(void) {
  nav_settings_t cfg = settings_get();
  lv_obj_set_style_bg_color(btnLora, lv_color_hex(cfg.showLora ? C_LORA : 0x13263A), 0);
  lv_obj_set_style_bg_color(btnAis, lv_color_hex(cfg.showAis ? C_AIS : 0x13263A), 0);
  float r = RADAR_RANGES[cfg.radarRange % 7];
  char b[24];
  snprintf(b, sizeof(b), r < 1 ? "%.2f nm" : "%.0f nm", r);
  lv_label_set_text(lblRange, b);
}

static void toggle_lora(lv_event_t* e) { nav_settings_t c = settings_get(); c.showLora = !c.showLora; settings_set(&c); update_buttons(); lv_obj_invalidate(scope); }
static void toggle_ais(lv_event_t* e) { nav_settings_t c = settings_get(); c.showAis = !c.showAis; settings_set(&c); update_buttons(); lv_obj_invalidate(scope); }
static void range_in(lv_event_t* e) { nav_settings_t c = settings_get(); if(c.radarRange > 0) c.radarRange--; settings_set(&c); update_buttons(); lv_obj_invalidate(scope); }
static void range_out(lv_event_t* e) { nav_settings_t c = settings_get(); if(c.radarRange < 6) c.radarRange++; settings_set(&c); update_buttons(); lv_obj_invalidate(scope); }

static lv_obj_t* button(lv_obj_t* parent, const char* t, lv_event_cb_t cb, int w) {
  lv_obj_t* b = lv_button_create(parent);
  lv_obj_set_size(b, w, 60);
  lv_obj_set_style_radius(b, 16, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(0x13263A), 0);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t* l = lv_label_create(b);
  lv_label_set_text(l, t);
  lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(l, lv_color_hex(0xE8F1F8), 0);
  lv_obj_center(l);
  return b;
}

lv_obj_t* radar_create(lv_obj_t* parent) {
  scope = lv_obj_create(parent);
  lv_obj_remove_style_all(scope);
  lv_obj_set_size(scope, LV_PCT(100), LV_PCT(100));
  lv_obj_clear_flag(scope, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(scope, scope_draw, LV_EVENT_DRAW_MAIN, NULL);
  lv_obj_t* bar = lv_obj_create(parent);
  lv_obj_remove_style_all(bar);
  lv_obj_set_size(bar, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_column(bar, 10, 0);
  lv_obj_align(bar, LV_ALIGN_TOP_LEFT, 12, 12);
  btnLora = button(bar, "LoRa", toggle_lora, 100);
  btnAis = button(bar, "AIS", toggle_ais, 100);
  lv_obj_t* bar2 = lv_obj_create(parent);
  lv_obj_remove_style_all(bar2);
  lv_obj_set_size(bar2, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(bar2, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(bar2, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_column(bar2, 10, 0);
  lv_obj_align(bar2, LV_ALIGN_TOP_RIGHT, -12, 12);
  button(bar2, LV_SYMBOL_MINUS, range_out, 64);
  lblRange = lv_label_create(bar2);
  lv_obj_set_style_text_font(lblRange, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(lblRange, lv_color_hex(0xE8F1F8), 0);
  button(bar2, LV_SYMBOL_PLUS, range_in, 64);
  update_buttons();
  return scope;
}

// Once a second while the page is shown
void radar_refresh(void) {
  if(!scope) return;
  nTg = traffic_copy(tg, MAX_TARGETS);
  lv_obj_invalidate(scope);
}

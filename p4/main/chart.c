// The chart: tiles from the microSD (/sdcard/tiles/z/x/y.jpg, 256 x 256, the same card as the Heltec node and
// the T-Deck), our boat, the boats heard over LoRa, the route, the track and the man overboard point.
// Drag to move (the chart stops following the boat), + and - to zoom, the target button to follow the boat
// again, NORD / ROTTA / PRUA for what points up.
// Waypoints as in the web app: a long press on the chart adds one there (its name is asked), a tap on one opens
// its card (go to, rename, delete). Lists, routes and the track are on the Waypoint page.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "nav.h"

#define TILE 256
#define SLOTS 72
#define ZOOM_MIN 3
#define ZOOM_MAX 18

typedef struct { lv_obj_t* img; int z, x, y; bool shown; } tile_slot_t;

static lv_obj_t *map, *overlay, *lblInfo, *lblNoChart, *btnFollow, *lblUp;
static bool moved = false;
static int32_t movedPx = 0;
static int upMode = 0;          // 0 north up, 1 course (GPS) up, 2 heading (compass) up
static float viewAngle = 0;     // the bearing pointing up on the screen
static float vsin = 0, vcos = 1;

// World offset from the centre -> screen offset from the centre, the view turned by viewAngle
static void rot_fwd(double dx, double dy, float* x, float* y) { *x = dx * vcos + dy * vsin; *y = -dx * vsin + dy * vcos; }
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

static void from_world(double x, double y, int z, double* lat, double* lon) {
  double n = world_size(z);
  *lon = x / n * 360.0 - 180.0;
  *lat = atan(sinh(M_PI * (1.0 - 2.0 * y / n))) * 180.0 / M_PI;
}

// Position -> point on the map object (relative to its top left corner)
static void to_screen(double lat, double lon, float* x, float* y) {
  double wx, wy;
  to_world(lat, lon, zoom, &wx, &wy);
  rot_fwd(wx - cx, wy - cy, x, y);
  *x += lv_obj_get_width(map) / 2.0f;
  *y += lv_obj_get_height(map) / 2.0f;
}

// Point on the map object -> position
static void from_screen(float x, float y, double* lat, double* lon) {
  float dx = x - lv_obj_get_width(map) / 2.0f, dy = y - lv_obj_get_height(map) / 2.0f;
  double wx = cx + dx * vcos - dy * vsin, wy = cy + dx * vsin + dy * vcos;
  from_world(wx, wy, zoom, lat, lon);
}

static void tile_set(tile_slot_t* s, int z, int x, int y) {
  s->z = z; s->x = x; s->y = y;
  const void* d = tiles_get(z, x, y);  // from the cache after the first time
  if(!d) {
    s->shown = false;
    lv_obj_add_flag(s->img, LV_OBJ_FLAG_HIDDEN);
    return;
  }
  if(lv_image_get_src(s->img) != d) lv_image_set_src(s->img, d);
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
  // Tiles covering the view; turned, the view needs the circle around it
  double half = viewAngle != 0 ? hypot(w, h) / 2.0 : 0;
  double hw = viewAngle != 0 ? half : w / 2.0, hh = viewAngle != 0 ? half : h / 2.0;
  int tx0 = (int)floor((cx - hw) / TILE), ty0 = (int)floor((cy - hh) / TILE);
  int tx1 = (int)floor((cx + hw - 1) / TILE), ty1 = (int)floor((cy + hh - 1) / TILE);
  int n = 1 << zoom, used = 0, found = 0;
  int32_t rot = (int32_t)lroundf(-viewAngle * 10);
  tiles_new_frame();
  for(int ty = ty0; ty <= ty1; ty++) {
    for(int tx = tx0; tx <= tx1 && used < SLOTS; tx++) {
      tile_slot_t* s = &slots[used++];
      if(ty < 0 || ty >= n) { s->shown = false; s->z = -1; lv_obj_add_flag(s->img, LV_OBJ_FLAG_HIDDEN); continue; }
      int wx = ((tx % n) + n) % n;
      tile_set(s, zoom, wx, ty);
      if(s->shown) {
        found++;
        // Placed as if not turned, then turned around the centre of the view
        int32_t px = (int32_t)lround(tx * TILE - cx + w / 2.0), py = (int32_t)lround(ty * TILE - cy + h / 2.0);
        lv_obj_set_pos(s->img, px, py);
        if(lv_image_get_rotation(s->img) != rot || rot != 0) {
          lv_image_set_pivot(s->img, w / 2 - px, h / 2 - py);
          lv_image_set_rotation(s->img, rot);
        }
      }
    }
  }
  for(int i = used; i < SLOTS; i++) { slots[i].shown = false; slots[i].z = -1; lv_obj_add_flag(slots[i].img, LV_OBJ_FLAG_HIDDEN); }
  if(found) lv_obj_add_flag(lblNoChart, LV_OBJ_FLAG_HIDDEN);
  else lv_obj_clear_flag(lblNoChart, LV_OBJ_FLAG_HIDDEN);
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

static void draw_dot(lv_layer_t* layer, float x, float y, float r, lv_color_t fill, lv_color_t edge) {
  lv_draw_rect_dsc_t d;
  lv_draw_rect_dsc_init(&d);
  d.bg_color = fill;
  d.radius = LV_RADIUS_CIRCLE;
  d.border_color = edge;
  d.border_width = 3;
  lv_area_t a = {(int32_t)(x - r), (int32_t)(y - r), (int32_t)(x + r), (int32_t)(y + r)};
  lv_draw_rect(layer, &d, &a);
}

static void draw_center_text(lv_layer_t* layer, float x, float y, const char* t, lv_color_t c) {
  lv_draw_label_dsc_t d;
  lv_draw_label_dsc_init(&d);
  d.color = c;
  d.font = &lv_font_montserrat_20;
  d.text = t;
  d.align = LV_TEXT_ALIGN_CENTER;
  lv_area_t a = {(int32_t)x - 30, (int32_t)y - 11, (int32_t)x + 30, (int32_t)y + 13};
  lv_draw_label(layer, &d, &a);
}

#define C_ROUTE 0xC2185B
#define C_TRACK 0x1E3A8A

static void draw_plot(lv_layer_t* layer, float ox, float oy, const nav_state_t* s) {
  // Track: skip points closer than 3 px to the last one drawn
  if(g_track.p && g_track.n > 1) {
    int start = (g_track.head - g_track.n + TRACK_MAX) % TRACK_MAX;
    float px = 0, py = 0;
    bool have = false;
    for(int i = 0; i < g_track.n; i++) {
      const track_pt_t* t = &g_track.p[(start + i) % TRACK_MAX];
      float x, y;
      to_screen(t->lat, t->lon, &x, &y);
      x += ox; y += oy;
      if(have && fabsf(x - px) + fabsf(y - py) < 3 && i != g_track.n - 1) continue;
      if(have) draw_line(layer, px, py, x, y, lv_color_hex(C_TRACK), 3);
      px = x; py = y; have = true;
    }
  }
  // Waypoints, the followed route and the line to the destination, as the web app draws them
  plan_lock();
  const rt_t* ar = plan_rt(g_plan.route);
  if(ar) {
    float px = 0, py = 0;
    bool have = false;
    for(int i = 0; i < ar->n; i++) {
      const wp_t* w = plan_wp(ar->wps[i]);
      if(!w) continue;
      float x, y;
      to_screen(w->lat, w->lon, &x, &y);
      x += ox; y += oy;
      if(have) {
        draw_line(layer, px, py, x, y, lv_color_hex(C_ROUTE), 4);
        float len = hypotf(x - px, y - py);
        if(len > 60) {  // an arrow in the middle of the leg, the way to go
          float ux = (x - px) / len, uy = (y - py) / len, mx = (x + px) / 2, my = (y + py) / 2;
          lv_draw_triangle_dsc_t d;
          lv_draw_triangle_dsc_init(&d);
          d.bg_color = lv_color_hex(C_ROUTE);
          d.bg_opa = LV_OPA_COVER;
          d.p[0].x = mx + ux * 12;            d.p[0].y = my + uy * 12;
          d.p[1].x = mx - ux * 8 - uy * 9;    d.p[1].y = my - uy * 8 + ux * 9;
          d.p[2].x = mx - ux * 8 + uy * 9;    d.p[2].y = my - uy * 8 - ux * 9;
          lv_draw_triangle(layer, &d);
        }
      }
      px = x; py = y; have = true;
    }
  }
  const wp_t* dw = plan_wp(g_plan.dest);
  if(s->gpsFix && dw) {
    float bx, by, dx, dy;
    to_screen(s->lat, s->lon, &bx, &by);
    to_screen(dw->lat, dw->lon, &dx, &dy);
    lv_draw_line_dsc_t l;
    lv_draw_line_dsc_init(&l);
    l.color = lv_color_hex(0xE5383B);
    l.width = 4;
    l.dash_width = 14;
    l.dash_gap = 10;
    l.p1.x = bx + ox; l.p1.y = by + oy;
    l.p2.x = dx + ox; l.p2.y = dy + oy;
    lv_draw_line(layer, &l);
  }
  int w0 = lv_obj_get_width(map), h0 = lv_obj_get_height(map);
  for(int i = 0; i < g_plan.nWps; i++) {
    const wp_t* w = &g_plan.wps[i];
    float x, y;
    to_screen(w->lat, w->lon, &x, &y);
    if(x < -60 || y < -60 || x > w0 + 60 || y > h0 + 60) continue;
    x += ox; y += oy;
    lv_color_t col = lv_color_hex(w->id == g_plan.dest ? 0xE5383B : 0x7A2EA0);
    lv_draw_arc_dsc_t a;
    lv_draw_arc_dsc_init(&a);
    a.color = col;
    a.width = 4;
    a.center.x = x; a.center.y = y;
    a.radius = 11;
    a.start_angle = 0; a.end_angle = 360;
    lv_draw_arc(layer, &a);
    draw_line(layer, x - 17, y, x + 17, y, col, 3);
    draw_line(layer, x, y - 17, x, y + 17, col, 3);
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.color = col;
    d.font = &lv_font_montserrat_20;
    d.text = w->name;
    d.align = LV_TEXT_ALIGN_CENTER;
    lv_area_t ta = {(int32_t)x - 120, (int32_t)y - 46, (int32_t)x + 120, (int32_t)y - 20};
    lv_draw_label(layer, &d, &ta);
  }
  plan_unlock();
  // Man overboard
  if(g_mob.active) {
    float mx2, my2;
    to_screen(g_mob.lat, g_mob.lon, &mx2, &my2);
    mx2 += ox; my2 += oy;
    if(s->gpsFix) {
      float bx, by;
      to_screen(s->lat, s->lon, &bx, &by);
      draw_line(layer, bx + ox, by + oy, mx2, my2, lv_color_hex(0xE53935), 4);
    }
    draw_dot(layer, mx2, my2, 26, lv_color_hex(0xE53935), lv_color_hex(0xFFFFFF));
    draw_center_text(layer, mx2, my2, "MOB", lv_color_hex(0xFFFFFF));
  }
}

static void overlay_draw(lv_event_t* e) {
  lv_layer_t* layer = lv_event_get_layer(e);
  lv_area_t area;
  lv_obj_get_coords(overlay, &area);
  float mx = (area.x1 + area.x2) / 2.0f, my = (area.y1 + area.y2) / 2.0f;
  nav_state_t s = nav_snapshot();
  draw_plot(layer, area.x1, area.y1, &s);
  // Other boats
  nav_settings_t cfg = settings_get();
  for(int i = 0; i < nTargets; i++) {
    const target_t* t = &targets[i];
    if(t->ais ? !cfg.showAis : !cfg.showLora) continue;
    double wx, wy;
    to_world(t->lat, t->lon, zoom, &wx, &wy);
    float x, y;
    rot_fwd(wx - cx, wy - cy, &x, &y);
    x += mx; y += my;
    if(x < area.x1 - 40 || x > area.x2 + 40 || y < area.y1 - 40 || y > area.y2 + 40) continue;
    lv_color_t col = t->alarm && !t->muted ? lv_color_hex(0xE53935) : (t->stale ? lv_color_hex(0x8A97A6) : lv_color_hex(t->ais ? 0x3B82F6 : 0xF08C00));
    if(t->sog > 0.5f && !t->stale) {
      float a = (t->cog - viewAngle) * (float)M_PI / 180.0f, len = 30 + t->sog * 4;
      draw_line(layer, x, y, x + sinf(a) * len, y - cosf(a) * len, col, 3);
    }
    draw_boat(layer, x, y, t->cog - viewAngle, 16, col);
    draw_text(layer, x + 18, y - 10, t->name, lv_color_hex(0x10202E));
  }
  // Our boat, with a line along the heading
  if(s.gpsFix) {
    double wx, wy;
    to_world(s.lat, s.lon, zoom, &wx, &wy);
    float x, y;
    rot_fwd(wx - cx, wy - cy, &x, &y);
    x += mx; y += my;
    float hdg = nav_heading() - viewAngle, a = hdg * (float)M_PI / 180.0f;
    draw_line(layer, x, y, x + sinf(a) * 90, y - cosf(a) * 90, lv_color_hex(0x0B1622), 3);
    draw_boat(layer, x, y, hdg, 22, lv_color_hex(0x0B1622));
    draw_boat(layer, x, y, hdg, 14, lv_color_hex(0x2ECC71));
  }
}

static void set_follow(bool on) {
  follow = on;
  lv_obj_set_style_bg_color(btnFollow, lv_color_hex(on ? 0x2ECC71 : 0x13263A), 0);
}

// The waypoint under a point of the map object, 0 if none
static int wp_hit(float x, float y) {
  int best = 0;
  float bd = 36 * 36;
  plan_lock();
  for(int i = 0; i < g_plan.nWps; i++) {
    float wx, wy;
    to_screen(g_plan.wps[i].lat, g_plan.wps[i].lon, &wx, &wy);
    float d = (wx - x) * (wx - x) + (wy - y) * (wy - y);
    if(d < bd) { bd = d; best = g_plan.wps[i].id; }
  }
  plan_unlock();
  return best;
}

static double newLat, newLon;
static void new_wp_named(const char* name, void* ctx) {
  int id = plan_add_wp(name, newLat, newLon);
  if(overlay) lv_obj_invalidate(overlay);
  if(id) plan_sheet(id);
}

static void local_point(lv_point_t* p) {
  lv_indev_get_point(lv_indev_active(), p);
  lv_area_t a;
  lv_obj_get_coords(map, &a);
  p->x -= a.x1;
  p->y -= a.y1;
}

static void map_event(lv_event_t* e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_indev_t* indev = lv_indev_active();
  if(!indev) return;
  lv_point_t p;
  if(code == LV_EVENT_PRESSED) {
    moved = false;
    movedPx = 0;
  } else if(code == LV_EVENT_LONG_PRESSED) {
    if(moved) return;
    local_point(&p);
    if(wp_hit(p.x, p.y)) return;
    from_screen(p.x, p.y, &newLat, &newLon);
    char def[16];
    plan_lock();
    snprintf(def, sizeof(def), "WP%d", g_plan.nextId);
    plan_unlock();
    ui_prompt("Nome del nuovo waypoint", def, new_wp_named, NULL);
  } else if(code == LV_EVENT_PRESSING) {
    lv_point_t v;
    lv_indev_get_vect(indev, &v);
    movedPx += LV_ABS(v.x) + LV_ABS(v.y);
    if(movedPx > 16) moved = true;
    if(!v.x && !v.y) return;
    // Screen movement back to the world, the view being turned
    cx -= v.x * vcos - v.y * vsin;
    cy -= v.x * vsin + v.y * vcos;
    if(follow) set_follow(false);
    layout();
  } else if(code == LV_EVENT_SHORT_CLICKED) {
    if(moved) return;
    local_point(&p);
    int id = wp_hit(p.x, p.y);
    if(id) plan_sheet(id);
  }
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
void chart_follow(void) { if(map) { set_follow(true); chart_refresh(); } }

void chart_center(double lat, double lon) {
  if(!map) return;
  set_follow(false);
  to_world(lat, lon, zoom, &cx, &cy);
  centred = true;
  layout();
}

static void show_up(void) {
  static const char* names[] = {"NORD", "ROTTA", "PRUA"};
  lv_label_set_text(lblUp, names[upMode % 3]);
}

// The bearing that should point up now
static float wanted_angle(void) {
  nav_state_t s = nav_snapshot();
  if(upMode == 1 && s.gpsFix && s.cog >= 0 && s.sog >= 0.5f) return s.cog;
  if(upMode == 1) return viewAngle;  // stopped: keep the last course
  if(upMode == 2) return nav_heading();
  return 0;
}

static void set_angle(float a, bool force) {
  float d = fabsf(fmodf(a - viewAngle + 540.0f, 360.0f) - 180.0f);
  if(!force && d < 3) return;  // small changes would redraw the whole chart for nothing
  viewAngle = fmodf(a + 360.0f, 360.0f);
  if(upMode == 0) viewAngle = 0;
  vsin = sinf(viewAngle * (float)M_PI / 180.0f);
  vcos = cosf(viewAngle * (float)M_PI / 180.0f);
}

static void btn_up(lv_event_t* e) {
  upMode = (upMode + 1) % 3;
  nav_settings_t st = settings_get();
  st.chartUp = upMode;
  settings_set(&st);
  show_up();
  set_angle(wanted_angle(), true);
  layout();
}

static lv_obj_t* map_button(lv_obj_t* parent, const char* sym, lv_event_cb_t cb) {
  lv_obj_t* b = lv_button_create(parent);
  lv_obj_set_size(b, 66, 66);
  lv_obj_set_style_radius(b, 33, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(0x13263A), 0);
  lv_obj_set_style_bg_opa(b, LV_OPA_90, 0);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
  lv_obj_t* l = lv_label_create(b);
  lv_label_set_text(l, sym);
  lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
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
  lv_obj_add_event_cb(map, map_event, LV_EVENT_ALL, NULL);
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
  lv_obj_align(lblNoChart, LV_ALIGN_BOTTOM_MID, 0, -120);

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
  lv_obj_set_size(col, 66, LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(col, 12, 0);
  lv_obj_align(col, LV_ALIGN_TOP_RIGHT, -12, 12);
  lv_obj_t* bu = map_button(col, "", btn_up);
  lblUp = lv_obj_get_child(bu, 0);
  lv_obj_set_style_text_font(lblUp, &lv_font_montserrat_16, 0);
  map_button(col, LV_SYMBOL_PLUS, btn_plus);
  map_button(col, LV_SYMBOL_MINUS, btn_minus);
  btnFollow = map_button(col, LV_SYMBOL_GPS, btn_follow);

  set_follow(true);
  upMode = st.chartUp % 3;
  show_up();
  viewAngle = 0;
  set_angle(wanted_angle(), true);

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
  set_angle(wanted_angle(), false);
  nTargets = traffic_copy(targets, MAX_TARGETS);
  char b[180];
  char nav[80] = "";
  if(s.gpsFix && g_mob.active) {
    snprintf(nav, sizeof(nav), "\nMOB %03d°  %.2f nm", (int)lround(nav_bearing(s.lat, s.lon, g_mob.lat, g_mob.lon)) % 360,
             nav_dist_nm(s.lat, s.lon, g_mob.lat, g_mob.lon));
  } else if(s.gpsFix) {
    plan_lock();
    const wp_t* w = plan_wp(g_plan.dest);
    if(w) {
      double d = nav_dist_nm(s.lat, s.lon, w->lat, w->lon);
      int brg = (int)lround(nav_bearing(s.lat, s.lon, w->lat, w->lon)) % 360;
      if(s.sog >= 0.5f) {
        int min = (int)lround(d / s.sog * 60);
        snprintf(nav, sizeof(nav), "\n%.12s  %03d°  %.2f nm  %d:%02d", w->name, brg, d, min / 60, min % 60);
      } else {
        snprintf(nav, sizeof(nav), "\n%.12s  %03d°  %.2f nm", w->name, brg, d);
      }
    }
    plan_unlock();
  }
  if(s.gpsFix) snprintf(b, sizeof(b), "%.1f kn  %03d°%s", s.sog, (int)lroundf(nav_heading()) % 360, nav);
  else snprintf(b, sizeof(b), "GPS senza fix");
  lv_label_set_text(lblInfo, b);
  layout();
}

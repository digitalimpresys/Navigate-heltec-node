// The compass page: a card that turns with the heading under a fixed lubber line, the heading in large figures,
// heel on an inclinometer below, rate of turn and calibration. The heading is the magnetic one (HDM) of the
// Giroscopio Esp-Now, heard by the Heltec; without it the card shows the GPS course.
#include <math.h>
#include <stdio.h>
#include "esp_timer.h"
#include "nav.h"

static lv_obj_t *dial, *lblHdg, *lblSrc, *lblHeel, *lblRot, *lblCal;
static float shownHdg = 0, shownRoll = 0;
static bool haveHdg = false;

typedef struct { float cx, cy, r, tx, ty, icx, icy, ir; } geom_t;

// Where things go: portrait, the card on top and the text and inclinometer below; landscape, side by side.
// Coordinates relative to the page.
static geom_t geom(float w, float h) {
  geom_t g;
  if(w > h * 1.3f) {
    g.r = fminf(w * 0.5f, h) / 2 - 30;
    g.cx = w * 0.27f; g.cy = h / 2 + 10;
    g.tx = w * 0.72f; g.ty = 30;
    g.ir = fminf(w * 0.2f, 200); g.icx = g.tx; g.icy = h - 20 - g.ir;
  } else {
    g.r = fminf(w, h * 0.70f) / 2 - 30;
    g.cx = w / 2; g.cy = g.r + 44;
    g.tx = w / 2; g.ty = g.cy + g.r + 24;
    g.ir = fminf(w * 0.38f, 240); g.icx = g.tx; g.icy = h - 20 - g.ir;
  }
  return g;
}

static void line(lv_layer_t* layer, float x1, float y1, float x2, float y2, lv_color_t c, int w) {
  lv_draw_line_dsc_t d;
  lv_draw_line_dsc_init(&d);
  d.color = c;
  d.width = w;
  d.round_start = d.round_end = 1;
  d.p1.x = x1; d.p1.y = y1; d.p2.x = x2; d.p2.y = y2;
  lv_draw_line(layer, &d);
}

static void label(lv_layer_t* layer, float cx, float cy, const char* t, const lv_font_t* f, lv_color_t c) {
  lv_draw_label_dsc_t d;
  lv_draw_label_dsc_init(&d);
  d.color = c;
  d.font = f;
  d.text = t;
  d.align = LV_TEXT_ALIGN_CENTER;
  int32_t h = lv_font_get_line_height(f);
  lv_area_t a = {(int32_t)cx - 60, (int32_t)(cy - h / 2), (int32_t)cx + 60, (int32_t)(cy + h / 2)};
  lv_draw_label(layer, &d, &a);
}

static void dial_draw(lv_event_t* e) {
  lv_layer_t* layer = lv_event_get_layer(e);
  lv_area_t a;
  lv_obj_get_coords(dial, &a);
  geom_t g = geom(lv_area_get_width(&a), lv_area_get_height(&a));
  float cx = a.x1 + g.cx, cy = a.y1 + g.cy, r = g.r;
  lv_color_t fg = lv_color_hex(0xE8F1F8), dim = lv_color_hex(0x7F97AD), red = lv_color_hex(0xE53935);

  // Ring
  lv_draw_arc_dsc_t arc;
  lv_draw_arc_dsc_init(&arc);
  arc.center.x = cx; arc.center.y = cy;
  arc.radius = r;
  arc.width = 4;
  arc.start_angle = 0; arc.end_angle = 360;
  arc.color = lv_color_hex(0x24415E);
  lv_draw_arc(layer, &arc);

  // Card: bearing b is drawn at screen angle (b - heading), 0 = up
  static const char* card[] = {"N", "30", "60", "E", "120", "150", "S", "210", "240", "W", "300", "330"};
  for(int b = 0; b < 360; b += 5) {
    float ang = (b - shownHdg) * (float)M_PI / 180.0f, s = sinf(ang), c = cosf(ang);
    float len = b % 30 == 0 ? 34 : (b % 10 == 0 ? 22 : 12);
    line(layer, cx + s * r, cy - c * r, cx + s * (r - len), cy - c * (r - len), b % 30 == 0 ? fg : dim, b % 10 == 0 ? 3 : 2);
    if(b % 30 == 0) {
      const char* t = card[b / 30];
      bool cardinal = b % 90 == 0;
      label(layer, cx + s * (r - 70), cy - c * (r - 70), t, cardinal ? &lv_font_montserrat_48 : &lv_font_montserrat_28,
            b == 0 ? red : (cardinal ? fg : dim));
    }
  }
  // Lubber line at the top, and the boat
  lv_draw_triangle_dsc_t t;
  lv_draw_triangle_dsc_init(&t);
  t.bg_color = lv_color_hex(0xF5A623);
  t.bg_opa = LV_OPA_COVER;
  t.p[0].x = cx; t.p[0].y = cy - r + 4;
  t.p[1].x = cx - 18; t.p[1].y = cy - r - 26;
  t.p[2].x = cx + 18; t.p[2].y = cy - r - 26;
  lv_draw_triangle(layer, &t);
  line(layer, cx, cy - r * 0.45f, cx, cy + r * 0.45f, lv_color_hex(0x24415E), 3);

  // Inclinometer: an arc of +-40 degrees with the ball at the heel
  float icx = a.x1 + g.icx, icy = a.y1 + g.icy, ir = g.ir;
  lv_draw_arc_dsc_init(&arc);
  arc.center.x = icx; arc.center.y = icy;
  arc.radius = ir;
  arc.width = 18;
  arc.start_angle = 50; arc.end_angle = 130;  // LVGL angles: 0 = right, clockwise; 90 = down
  arc.color = lv_color_hex(0x13263A);
  arc.rounded = 1;
  lv_draw_arc(layer, &arc);
  for(int d = -40; d <= 40; d += 10) {
    float an = (90 - d) * (float)M_PI / 180.0f;
    line(layer, icx + cosf(an) * (ir - 14), icy + sinf(an) * (ir - 14), icx + cosf(an) * (ir + 14), icy + sinf(an) * (ir + 14),
         d == 0 ? fg : dim, 2);
  }
  float roll = fmaxf(-40, fminf(40, shownRoll));
  float an = (90 - roll) * (float)M_PI / 180.0f;
  lv_draw_rect_dsc_t ball;
  lv_draw_rect_dsc_init(&ball);
  ball.bg_color = lv_color_hex(0x2ECC71);
  ball.radius = LV_RADIUS_CIRCLE;
  float bx = icx + cosf(an) * ir, by = icy + sinf(an) * ir;
  lv_area_t ba = {(int32_t)bx - 14, (int32_t)by - 14, (int32_t)bx + 14, (int32_t)by + 14};
  lv_draw_rect(layer, &ball, &ba);
}

lv_obj_t* compass_create(lv_obj_t* parent) {
  dial = lv_obj_create(parent);
  lv_obj_remove_style_all(dial);
  lv_obj_set_size(dial, LV_PCT(100), LV_PCT(100));
  lv_obj_clear_flag(dial, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(dial, dial_draw, LV_EVENT_DRAW_MAIN, NULL);

  lblHdg = lv_label_create(dial);
  lv_obj_set_style_text_font(lblHdg, &lv_font_montserrat_48, 0);
  lv_obj_set_style_text_color(lblHdg, lv_color_hex(0xE8F1F8), 0);
  lblSrc = lv_label_create(dial);
  lv_obj_set_style_text_font(lblSrc, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(lblSrc, lv_color_hex(0x7F97AD), 0);
  lblHeel = lv_label_create(dial);
  lv_obj_set_style_text_font(lblHeel, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(lblHeel, lv_color_hex(0xE8F1F8), 0);
  lblRot = lv_label_create(dial);
  lv_obj_set_style_text_font(lblRot, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(lblRot, lv_color_hex(0xE8F1F8), 0);
  lblCal = lv_label_create(dial);
  lv_obj_t* all[] = {lblHdg, lblSrc, lblHeel, lblRot};
  for(int i = 0; i < 4; i++) { lv_obj_set_width(all[i], 560); lv_obj_set_style_text_align(all[i], LV_TEXT_ALIGN_CENTER, 0); }
  lv_obj_set_style_text_font(lblCal, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_color(lblCal, lv_color_hex(0x7F97AD), 0);
  lv_obj_set_width(lblCal, 560);
  lv_label_set_long_mode(lblCal, LV_LABEL_LONG_WRAP);
  lv_obj_set_style_text_align(lblCal, LV_TEXT_ALIGN_CENTER, 0);
  haveHdg = false;
  compass_refresh();
  return dial;
}

// 4 times a second while the page is shown
void compass_refresh(void) {
  if(!dial) return;
  nav_state_t s = nav_snapshot();
  int64_t now = esp_timer_get_time();
  bool imu = s.imuLastUs && now - s.imuLastUs < 3000000;
  bool mag = imu && s.hdgValid;
  float target = nav_heading();
  // Smooth turn of the card, the short way round
  if(!haveHdg) { shownHdg = target; haveHdg = true; }
  float d = fmodf(target - shownHdg + 540.0f, 360.0f) - 180.0f;
  shownHdg = fmodf(shownHdg + d * 0.5f + 360.0f, 360.0f);
  shownRoll += ((imu ? s.roll : 0) - shownRoll) * 0.5f;

  lv_obj_update_layout(dial);
  geom_t g = geom(lv_obj_get_width(dial), lv_obj_get_height(dial));
  char b[96];
  snprintf(b, sizeof(b), "%03d°", (int)lroundf(target) % 360);
  lv_label_set_text(lblHdg, b);
  lv_obj_set_pos(lblHdg, (int)g.cx - 280, (int)g.cy - 64);
  lv_label_set_text(lblSrc, mag ? "prua magnetica" : (s.gpsFix ? "rotta GPS (nessuna bussola)" : "nessuna bussola, nessun GPS"));
  lv_obj_set_pos(lblSrc, (int)g.cx - 280, (int)g.cy - 6);
  if(imu) {
    snprintf(b, sizeof(b), "Sbandamento %d° %s", (int)lroundf(fabsf(s.roll)), s.roll > 0.5f ? "a dritta" : (s.roll < -0.5f ? "a sinistra" : ""));
    lv_label_set_text(lblHeel, b);
    snprintf(b, sizeof(b), "Accostata %+d°/min\nBeccheggio %+d°", (int)lroundf(s.rot), (int)lroundf(s.pitch));
    lv_label_set_text(lblRot, b);
    static const char* cal[] = {"0 di 3: non tarata, prua poco affidabile", "1 di 3: taratura scarsa", "2 di 3: taratura buona",
                                "3 di 3: taratura ottima"};
    snprintf(b, sizeof(b), "Taratura bussola %s", cal[s.imuCal & 3]);
    lv_label_set_text(lblCal, b);
  } else {
    lv_label_set_text(lblHeel, "");
    lv_label_set_text(lblRot, "");
    lv_label_set_text(lblCal, "Bussola ESP-NOW non ricevuta dalla Heltec");
  }
  lv_obj_set_pos(lblHeel, (int)g.tx - 280, (int)g.ty);
  lv_obj_set_pos(lblRot, (int)g.tx - 280, (int)g.ty + 44);
  lv_obj_set_pos(lblCal, (int)g.tx - 280, (int)g.ty + 130);
  lv_obj_invalidate(dial);
}

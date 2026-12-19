// The Waypoint page of the screen, made like the one of the web app: three tabs, Waypoint / Rotte / Tracciato.
//   Waypoint: "add one here" (the boat's position), then a card for each: go to / cancel, show on the chart,
//             rename, delete.
//   Rotte:    "new route", then a card for each: follow / stop, edit (legs moved up and down, removed, waypoints
//             added from the list), rename, delete.
//   Tracciato: points and length of the track, a new track.
// Also: the card of a waypoint tapped on the chart, and the two dialogs (a name with its own keyboard above it,
// a yes / no question), drawn over everything.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "nav.h"

#define C_BG 0x0B1622
#define C_TILE 0x13263A
#define C_LINE 0x24415E
#define C_TEXT 0xE8F1F8
#define C_DIM 0x7F97AD
#define C_OK 0x2ECC71
#define C_WARN 0xF5A623
#define C_RED 0xE53935
#define C_DEST 0xE5383B

static lv_obj_t *page, *segBtn[3], *list;
static int seg = 0;              // 0 waypoints, 1 routes, 2 track
static int editRoute = 0;        // the route being edited, 0 = none
static uint32_t shownVersion = 0;
static int64_t shownUs = 0;

// ---------- small helpers ----------
static lv_obj_t* label(lv_obj_t* parent, const char* t, const lv_font_t* f, uint32_t color) {
  lv_obj_t* l = lv_label_create(parent);
  lv_label_set_text(l, t);
  lv_obj_set_style_text_font(l, f, 0);
  lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
  return l;
}

static lv_obj_t* button(lv_obj_t* parent, const char* t, uint32_t bg, lv_event_cb_t cb, intptr_t data) {
  lv_obj_t* b = lv_button_create(parent);
  lv_obj_set_height(b, 64);
  lv_obj_set_style_pad_hor(b, 20, 0);
  lv_obj_set_style_radius(b, 14, 0);
  lv_obj_set_style_shadow_width(b, 0, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(bg), 0);
  if(cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, (void*)data);
  lv_obj_t* l = label(b, t, &lv_font_montserrat_20, bg == C_OK || bg == C_WARN ? C_BG : C_TEXT);
  lv_obj_center(l);
  return b;
}

static lv_obj_t* card(lv_obj_t* parent) {
  lv_obj_t* c = lv_obj_create(parent);
  lv_obj_set_size(c, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_style_bg_color(c, lv_color_hex(C_TILE), 0);
  lv_obj_set_style_border_color(c, lv_color_hex(C_LINE), 0);
  lv_obj_set_style_border_width(c, 2, 0);
  lv_obj_set_style_radius(c, 16, 0);
  lv_obj_set_style_pad_all(c, 14, 0);
  lv_obj_set_style_pad_row(c, 8, 0);
  lv_obj_set_flex_flow(c, LV_FLEX_FLOW_COLUMN);
  lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
  return c;
}

static lv_obj_t* row(lv_obj_t* parent) {
  lv_obj_t* r = lv_obj_create(parent);
  lv_obj_remove_style_all(r);
  lv_obj_set_size(r, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(r, LV_FLEX_FLOW_ROW_WRAP);
  lv_obj_set_style_pad_column(r, 10, 0);
  lv_obj_set_style_pad_row(r, 10, 0);
  lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  return r;
}

static void wp_sub(char* out, size_t n, const wp_t* w) {
  nav_state_t s = nav_snapshot();
  if(s.gpsFix)
    snprintf(out, n, "%.2f nm  -  %03d°  -  %.5f, %.5f", nav_dist_nm(s.lat, s.lon, w->lat, w->lon),
             (int)lround(nav_bearing(s.lat, s.lon, w->lat, w->lon)) % 360, w->lat, w->lon);
  else snprintf(out, n, "%.5f, %.5f", w->lat, w->lon);
}

// ---------- dialogs ----------
static lv_obj_t *dlg, *dlgTa;
static void (*promptDone)(const char*, void*);
static void (*confirmDone)(void*);
static void* dlgCtx;

void ui_navbar_show(void);
void ui_navbar_hide(void);
static void dlg_close(void) {
  if(dlg) lv_obj_delete_async(dlg);
  dlg = dlgTa = NULL;
  ui_navbar_show();
}

static void prompt_ok(lv_event_t* e) {
  char t[24];
  snprintf(t, sizeof(t), "%s", dlgTa ? lv_textarea_get_text(dlgTa) : "");
  // no spaces at the ends
  char* p = t;
  while(*p == ' ') p++;
  size_t k = strlen(p);
  while(k && p[k - 1] == ' ') p[--k] = '\0';
  void (*done)(const char*, void*) = promptDone;
  void* ctx = dlgCtx;
  dlg_close();
  if(done && *p) done(p, ctx);
}
static void dlg_cancel(lv_event_t* e) { dlg_close(); }
static void kb_event(lv_event_t* e) {
  lv_event_code_t c = lv_event_get_code(e);
  if(c == LV_EVENT_READY) prompt_ok(e);
  else if(c == LV_EVENT_CANCEL) dlg_close();
}

static lv_obj_t* dlg_base(void) {
  if(dlg) lv_obj_delete(dlg);
  ui_navbar_hide();
  dlg = lv_obj_create(lv_layer_top());
  lv_obj_remove_style_all(dlg);
  lv_obj_set_size(dlg, LV_PCT(100), LV_PCT(100));
  lv_obj_set_style_bg_color(dlg, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(dlg, LV_OPA_60, 0);
  lv_obj_add_flag(dlg, LV_OBJ_FLAG_CLICKABLE);  // nothing underneath gets the touches
  lv_obj_t* c = card(dlg);
  lv_obj_set_width(c, LV_PCT(92));
  lv_obj_set_style_bg_color(c, lv_color_hex(C_BG), 0);
  lv_obj_set_style_pad_all(c, 20, 0);
  lv_obj_set_style_pad_row(c, 16, 0);
  lv_obj_align(c, LV_ALIGN_TOP_MID, 0, 40);
  return c;
}

// A name to write: the field at the top, the keyboard under it, nothing covered
void ui_prompt(const char* title, const char* initial, void (*done)(const char*, void*), void* ctx) {
  promptDone = done;
  dlgCtx = ctx;
  lv_obj_t* c = dlg_base();
  label(c, title, &lv_font_montserrat_28, C_TEXT);
  dlgTa = lv_textarea_create(c);
  lv_textarea_set_one_line(dlgTa, true);
  lv_textarea_set_max_length(dlgTa, 20);
  lv_textarea_set_text(dlgTa, initial ? initial : "");
  lv_obj_set_width(dlgTa, LV_PCT(100));
  lv_obj_set_style_text_font(dlgTa, &lv_font_montserrat_28, 0);
  lv_obj_add_state(dlgTa, LV_STATE_FOCUSED);
  lv_obj_t* r = row(c);
  lv_obj_set_flex_align(r, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  button(r, "Annulla", C_TILE, dlg_cancel, 0);
  button(r, "OK", C_OK, prompt_ok, 0);
  lv_obj_t* kb = lv_keyboard_create(dlg);
  lv_obj_set_size(kb, LV_PCT(100), LV_PCT(40));
  lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_keyboard_set_textarea(kb, dlgTa);
  lv_obj_add_event_cb(kb, kb_event, LV_EVENT_ALL, NULL);
}

static void confirm_yes(lv_event_t* e) {
  void (*done)(void*) = confirmDone;
  void* ctx = dlgCtx;
  dlg_close();
  if(done) done(ctx);
}

void ui_confirm(const char* question, const char* yes, void (*done)(void*), void* ctx) {
  confirmDone = done;
  dlgCtx = ctx;
  lv_obj_t* c = dlg_base();
  lv_obj_align(c, LV_ALIGN_CENTER, 0, 0);
  lv_obj_t* q = label(c, question, &lv_font_montserrat_28, C_TEXT);
  lv_obj_set_width(q, LV_PCT(100));
  lv_label_set_long_mode(q, LV_LABEL_LONG_WRAP);
  lv_obj_t* r = row(c);
  lv_obj_set_flex_align(r, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  button(r, "Annulla", C_TILE, dlg_cancel, 0);
  button(r, yes, C_RED, confirm_yes, 0);
}

// ---------- actions ----------
static void changed(void) { plan_page_refresh(true); }

static void do_rename_wp(const char* t, void* ctx) { plan_rename_wp((int)(intptr_t)ctx, t); changed(); }
static void do_delete_wp(void* ctx) { plan_delete_wp((int)(intptr_t)ctx); changed(); }
static void do_rename_rt(const char* t, void* ctx) { plan_rename_route((int)(intptr_t)ctx, t); changed(); }
static void do_delete_rt(void* ctx) { int id = (int)(intptr_t)ctx; plan_delete_route(id); if(editRoute == id) editRoute = 0; changed(); }
static void do_new_rt(const char* t, void* ctx) { editRoute = plan_new_route(t); changed(); }
static void do_new_wp(const char* t, void* ctx) {
  nav_state_t s = nav_snapshot();
  if(s.gpsFix) plan_add_wp(t, s.lat, s.lon);
  changed();
}
static void do_new_track(void* ctx) { track_clear(); changed(); }

static void name_of_wp(int id, char* out, size_t n) {
  plan_lock();
  wp_t* w = plan_wp(id);
  snprintf(out, n, "%s", w ? w->name : "");
  plan_unlock();
}
static void name_of_rt(int id, char* out, size_t n) {
  plan_lock();
  rt_t* r = plan_rt(id);
  snprintf(out, n, "%s", r ? r->name : "");
  plan_unlock();
}

static void wp_go(lv_event_t* e) { plan_go((int)(intptr_t)lv_event_get_user_data(e)); changed(); }
static void wp_show(lv_event_t* e) {
  int id = (int)(intptr_t)lv_event_get_user_data(e);
  plan_lock();
  wp_t* w = plan_wp(id);
  double la = w ? w->lat : 0, lo = w ? w->lon : 0;
  plan_unlock();
  if(w) ui_show_chart_at(la, lo);
}
static void wp_rename(lv_event_t* e) {
  int id = (int)(intptr_t)lv_event_get_user_data(e);
  char n[24];
  name_of_wp(id, n, sizeof(n));
  ui_prompt("Nome del waypoint", n, do_rename_wp, (void*)(intptr_t)id);
}
static void wp_delete(lv_event_t* e) {
  ui_confirm("Eliminare questo waypoint?", "Elimina", do_delete_wp, lv_event_get_user_data(e));
}
static void wp_here(lv_event_t* e) {
  if(!nav_snapshot().gpsFix) { ui_confirm("Serve il fix GPS per mettere un waypoint qui.", "OK", NULL, NULL); return; }
  char def[16];
  plan_lock();
  snprintf(def, sizeof(def), "WP%d", g_plan.nextId);
  plan_unlock();
  ui_prompt("Nome del waypoint", def, do_new_wp, NULL);
}

static void rt_follow(lv_event_t* e) {
  int id = (int)(intptr_t)lv_event_get_user_data(e);
  plan_lock();
  rt_t* r = plan_rt(id);
  bool empty = r && g_plan.route != id && plan_route_nm(r, 0) == 0 && (r->n == 0 || !plan_wp(r->wps[0]));
  plan_unlock();
  if(empty) { ui_confirm("Nessun waypoint in questa rotta.", "OK", NULL, NULL); return; }
  plan_follow(id);
  changed();
}
static void rt_edit(lv_event_t* e) { editRoute = (int)(intptr_t)lv_event_get_user_data(e); changed(); }
static void rt_rename(lv_event_t* e) {
  int id = (int)(intptr_t)lv_event_get_user_data(e);
  char n[24];
  name_of_rt(id, n, sizeof(n));
  ui_prompt("Nome della rotta", n, do_rename_rt, (void*)(intptr_t)id);
}
static void rt_delete(lv_event_t* e) { ui_confirm("Eliminare questa rotta?", "Elimina", do_delete_rt, lv_event_get_user_data(e)); }
static void rt_new(lv_event_t* e) {
  char def[20];
  plan_lock();
  snprintf(def, sizeof(def), "Rotta %d", g_plan.nextRouteId);
  plan_unlock();
  ui_prompt("Nome della rotta", def, do_new_rt, NULL);
}
static void leg_up(lv_event_t* e) { plan_route_move(editRoute, (int)(intptr_t)lv_event_get_user_data(e), -1); changed(); }
static void leg_down(lv_event_t* e) { plan_route_move(editRoute, (int)(intptr_t)lv_event_get_user_data(e), 1); changed(); }
static void leg_del(lv_event_t* e) { plan_route_remove(editRoute, (int)(intptr_t)lv_event_get_user_data(e)); changed(); }
static void leg_add(lv_event_t* e) { plan_route_add(editRoute, (int)(intptr_t)lv_event_get_user_data(e)); changed(); }
static void rt_done(lv_event_t* e) { editRoute = 0; changed(); }
static void trk_new(lv_event_t* e) {
  ui_confirm("Iniziare un nuovo tracciato? Quello attuale viene cancellato.", "Nuovo", do_new_track, NULL);
}

static void seg_click(lv_event_t* e) {
  seg = (int)(intptr_t)lv_event_get_user_data(e);
  editRoute = 0;
  changed();
}

// ---------- the page ----------
static void draw_waypoints(void) {
  lv_obj_t* r = row(list);
  button(r, LV_SYMBOL_PLUS " Aggiungi waypoint qui", C_OK, wp_here, 0);
  plan_lock();
  if(!g_plan.nWps) label(list, "Nessun waypoint", &lv_font_montserrat_20, C_DIM);
  for(int i = 0; i < g_plan.nWps; i++) {
    const wp_t* w = &g_plan.wps[i];
    bool dest = w->id == g_plan.dest;
    lv_obj_t* c = card(list);
    char t[80];
    snprintf(t, sizeof(t), "%s%s", w->name, dest ? "   [DESTINAZIONE]" : "");
    label(c, t, &lv_font_montserrat_28, dest ? C_DEST : C_TEXT);
    wp_sub(t, sizeof(t), w);
    label(c, t, &lv_font_montserrat_20, C_DIM);
    lv_obj_t* b = row(c);
    intptr_t id = w->id;
    button(b, dest ? "Annulla" : "Vai", dest ? C_WARN : C_OK, wp_go, id);
    button(b, "Mostra sulla carta", C_LINE, wp_show, id);
    button(b, "Rinomina", C_LINE, wp_rename, id);
    button(b, "Elimina", C_RED, wp_delete, id);
  }
  plan_unlock();
  label(list, "Tocco lungo sulla carta per aggiungere un waypoint in quel punto; tocco su un waypoint per le sue azioni.",
        &lv_font_montserrat_16, C_DIM);
}

static void draw_route_edit(rt_t* r) {
  lv_obj_t* c = card(list);
  label(c, r->name, &lv_font_montserrat_28, C_TEXT);
  char t[80];
  snprintf(t, sizeof(t), "Totale %.2f nm", plan_route_nm(r, 0));
  label(c, t, &lv_font_montserrat_20, C_DIM);
  if(!r->n) label(c, "Nessun waypoint in questa rotta", &lv_font_montserrat_20, C_DIM);
  for(int i = 0; i < r->n; i++) {
    const wp_t* w = plan_wp(r->wps[i]);
    lv_obj_t* l = row(c);
    snprintf(t, sizeof(t), "%d. %s", i + 1, w ? w->name : "?");
    lv_obj_t* lb = label(l, t, &lv_font_montserrat_28, C_TEXT);
    lv_obj_set_flex_grow(lb, 1);
    button(l, LV_SYMBOL_UP, C_LINE, leg_up, i);
    button(l, LV_SYMBOL_DOWN, C_LINE, leg_down, i);
    button(l, LV_SYMBOL_CLOSE, C_RED, leg_del, i);
  }
  label(c, "Aggiungi un waypoint alla rotta", &lv_font_montserrat_20, C_DIM);
  if(!g_plan.nWps) label(c, "Crea prima dei waypoint", &lv_font_montserrat_20, C_DIM);
  lv_obj_t* chips = row(c);
  for(int i = 0; i < g_plan.nWps; i++) {
    snprintf(t, sizeof(t), "+ %s", g_plan.wps[i].name);
    button(chips, t, C_LINE, leg_add, g_plan.wps[i].id);
  }
  lv_obj_t* b = row(c);
  button(b, "Fine", C_OK, rt_done, 0);
}

static void draw_routes(void) {
  plan_lock();
  rt_t* er = plan_rt(editRoute);
  if(er) { draw_route_edit(er); plan_unlock(); return; }
  editRoute = 0;
  lv_obj_t* r0 = row(list);
  button(r0, LV_SYMBOL_PLUS " Nuova rotta", C_OK, rt_new, 0);
  if(!g_plan.nRoutes) label(list, "Nessuna rotta", &lv_font_montserrat_20, C_DIM);
  nav_state_t s = nav_snapshot();
  for(int i = 0; i < g_plan.nRoutes; i++) {
    const rt_t* r = &g_plan.routes[i];
    bool on = r->id == g_plan.route;
    lv_obj_t* c = card(list);
    char t[200];
    snprintf(t, sizeof(t), "%s%s", r->name, on ? "   [ATTIVA]" : "");
    label(c, t, &lv_font_montserrat_28, on ? C_OK : C_TEXT);
    int k = snprintf(t, sizeof(t), "%d waypoint  -  totale %.2f nm", r->n, plan_route_nm(r, 0));
    if(on && s.gpsFix) {
      const wp_t* d = plan_wp(g_plan.dest);
      int at = -1;
      for(int j = 0; j < r->n; j++) if(r->wps[j] == g_plan.dest) at = j;
      if(d && at >= 0)
        snprintf(t + k, sizeof(t) - k, "  -  mancano %.2f nm", nav_dist_nm(s.lat, s.lon, d->lat, d->lon) + plan_route_nm(r, at));
    }
    label(c, t, &lv_font_montserrat_20, C_DIM);
    t[0] = '\0';
    k = 0;
    for(int j = 0; j < r->n && k < (int)sizeof(t) - 30; j++) {
      const wp_t* w = plan_wp(r->wps[j]);
      if(w) k += snprintf(t + k, sizeof(t) - k, "%s%s", k ? " > " : "", w->name);
    }
    if(t[0]) {
      lv_obj_t* l = label(c, t, &lv_font_montserrat_20, C_DIM);
      lv_obj_set_width(l, LV_PCT(100));
      lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    }
    lv_obj_t* b = row(c);
    intptr_t id = r->id;
    button(b, on ? "Annulla" : "Segui", on ? C_WARN : C_OK, rt_follow, id);
    button(b, "Modifica", C_LINE, rt_edit, id);
    button(b, "Rinomina", C_LINE, rt_rename, id);
    button(b, "Elimina", C_RED, rt_delete, id);
  }
  plan_unlock();
}

static void draw_track(void) {
  lv_obj_t* c = card(list);
  label(c, "Tracciato della barca", &lv_font_montserrat_28, C_TEXT);
  int n = g_track.n;
  double nm = 0;
  if(g_track.p && n > 1) {
    int start = (g_track.head - n + TRACK_MAX) % TRACK_MAX;
    for(int i = 1; i < n; i++) {
      const track_pt_t* a = &g_track.p[(start + i - 1) % TRACK_MAX];
      const track_pt_t* b = &g_track.p[(start + i) % TRACK_MAX];
      nm += nav_dist_nm(a->lat, a->lon, b->lat, b->lon);
    }
  }
  char t[120];
  if(n) snprintf(t, sizeof(t), "Punti %d  -  lunghezza %.2f nm", n, nm);
  else snprintf(t, sizeof(t), "Ancora nessun punto: la barca non si è mossa.");
  label(c, t, &lv_font_montserrat_20, C_DIM);
  lv_obj_t* b = row(c);
  button(b, "Nuovo tracciato", C_RED, trk_new, 0);
  lv_obj_t* h = label(c, "Il P4 registra un punto ogni 15 metri percorsi; il tracciato si salva come GPX dalla web app. "
                         "Un nuovo tracciato cancella quello attuale.", &lv_font_montserrat_16, C_DIM);
  lv_obj_set_width(h, LV_PCT(100));
  lv_label_set_long_mode(h, LV_LABEL_LONG_WRAP);
}

void plan_page_refresh(bool force) {
  if(!page || lv_obj_has_flag(lv_obj_get_parent(page), LV_OBJ_FLAG_HIDDEN)) return;
  int64_t now = esp_timer_get_time();
  plan_lock();
  uint32_t v = g_plan.version;
  plan_unlock();
  // the distances change too: a redraw every 5 s, the scroll position kept
  if(!force && v == shownVersion && now - shownUs < 5000000) return;
  shownVersion = v;
  shownUs = now;
  for(int i = 0; i < 3; i++) lv_obj_set_style_bg_color(segBtn[i], lv_color_hex(i == seg ? C_OK : C_TILE), 0);
  for(int i = 0; i < 3; i++) lv_obj_set_style_text_color(lv_obj_get_child(segBtn[i], 0), lv_color_hex(i == seg ? C_BG : C_TEXT), 0);
  int32_t y = lv_obj_get_scroll_y(list);
  lv_obj_clean(list);
  if(seg == 0) draw_waypoints();
  else if(seg == 1) draw_routes();
  else draw_track();
  lv_obj_update_layout(list);
  lv_obj_scroll_to_y(list, y, LV_ANIM_OFF);
}

void plan_page_create(lv_obj_t* parent) {
  page = lv_obj_create(parent);
  lv_obj_remove_style_all(page);
  lv_obj_set_size(page, LV_PCT(100), LV_PCT(100));
  lv_obj_set_style_pad_hor(page, 14, 0);
  lv_obj_set_style_pad_top(page, 12, 0);
  lv_obj_set_flex_flow(page, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(page, 12, 0);
  lv_obj_clear_flag(page, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_t* tabs = row(page);
  lv_obj_set_flex_flow(tabs, LV_FLEX_FLOW_ROW);
  static const char* names[3] = {"Waypoint", "Rotte", "Tracciato"};
  for(int i = 0; i < 3; i++) {
    segBtn[i] = button(tabs, names[i], C_TILE, seg_click, i);
    lv_obj_set_flex_grow(segBtn[i], 1);
  }
  list = lv_obj_create(page);
  lv_obj_remove_style_all(list);
  lv_obj_set_width(list, LV_PCT(100));
  lv_obj_set_flex_grow(list, 1);
  lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(list, 12, 0);
  lv_obj_set_style_pad_bottom(list, 20, 0);
  lv_obj_add_flag(list, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_scroll_dir(list, LV_DIR_VER);
  shownVersion = 0;
  editRoute = 0;
}

// ---------- the card of a waypoint tapped on the chart ----------
static lv_obj_t* sheet;
static void sheet_close(lv_event_t* e) { if(sheet) lv_obj_delete_async(sheet); sheet = NULL; }
static void sheet_go(lv_event_t* e) { plan_go((int)(intptr_t)lv_event_get_user_data(e)); sheet_close(e); }
static void sheet_rename(lv_event_t* e) { sheet_close(e); wp_rename(e); }
static void sheet_delete(lv_event_t* e) { sheet_close(e); wp_delete(e); }

void plan_sheet(int id) {
  if(sheet) lv_obj_delete(sheet);
  sheet = NULL;
  plan_lock();
  wp_t* w = plan_wp(id);
  if(!w) { plan_unlock(); return; }
  bool dest = g_plan.dest == id;
  char name[24], sub[80];
  snprintf(name, sizeof(name), "%s", w->name);
  wp_sub(sub, sizeof(sub), w);
  plan_unlock();
  sheet = card(lv_layer_top());
  lv_obj_set_width(sheet, LV_PCT(94));
  lv_obj_set_style_bg_color(sheet, lv_color_hex(C_BG), 0);
  lv_obj_set_style_shadow_width(sheet, 30, 0);
  lv_obj_set_style_shadow_opa(sheet, LV_OPA_60, 0);
  lv_obj_align(sheet, LV_ALIGN_BOTTOM_MID, 0, -110);  // above the floating page bar
  label(sheet, name, &lv_font_montserrat_28, dest ? C_DEST : C_TEXT);
  label(sheet, sub, &lv_font_montserrat_20, C_DIM);
  lv_obj_t* b = row(sheet);
  button(b, dest ? "Annulla" : "Vai", dest ? C_WARN : C_OK, sheet_go, id);
  button(b, "Rinomina", C_LINE, sheet_rename, id);
  button(b, "Elimina", C_RED, sheet_delete, id);
  button(b, "Chiudi", C_TILE, sheet_close, 0);
}

// The screen is being built again (turned): everything on the top layer goes
void plan_ui_reset(void) {
  dlg = dlgTa = NULL;
  sheet = NULL;
  page = list = NULL;
}

bool plan_dialog_open(void) { return dlg != NULL; }

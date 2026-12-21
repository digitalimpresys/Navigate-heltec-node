// The 10.1" screen (800 x 1280), LVGL 9 through the Waveshare board support package.
// Header with the clock and the status strip, four pages chosen at the bottom (Chart, Instruments, Boats,
// Settings), a red banner over everything when a boat is on a collision course.
// Portrait, or landscape with the screen turned left or right (Settings): the whole screen is rebuilt.
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lvgl.h"
#include "indev/lv_indev_private.h"
#include "nav.h"

#define C_BG 0x0B1622
#define C_TILE 0x13263A
#define C_LINE 0x24415E
#define C_TEXT 0xE8F1F8
#define C_DIM 0x7F97AD
#define C_OK 0x2ECC71
#define C_WARN 0xF5A623
#define C_OFF 0x55657A
#define C_ALARM 0xE53935

#define NAVBAR_H 84
enum { PAGE_CHART, PAGE_RADAR, PAGE_INSTR, PAGE_COMPASS, PAGE_WP, PAGE_BOATS, PAGE_CHAT, PAGE_SETUP, PAGES };

static const char* TAG = "ui";
static lv_display_t* disp;
static int page = PAGE_CHART;
static lv_obj_t *pages[PAGES], *navBtn[PAGES], *navBar;
static lv_obj_t *lblClock, *lblFoot;
static lv_obj_t *pillLora, *pillGps, *pillImu, *pillSd;
static lv_obj_t *valSog, *valCog, *valHdg, *valRoll, *valRot, *valLora, *subLora, *valLat, *valLon, *subPos;
static lv_obj_t *boatTable, *boatEmpty, *boatDlg;
static target_t boatShown[MAX_TARGETS];
static int boatShownN = 0;
static lv_obj_t *alarmBar, *alarmText;
static lv_obj_t *mobBtn, *mobBar, *mobText;
static int32_t mobMoved = 0;
static lv_obj_t *taName, *kb;
static lv_obj_t *chatList, *chatTa, *navChatLabel;
static uint32_t chatShownStamp = 0xFFFFFFFF;
static uint32_t chatToIds[MAX_TARGETS + 1];
static char chatToNames[MAX_TARGETS + 1][NAV_NAME_LEN];
static int chatToCount = 0;
static chat_msg_t chatBuf[30];
static target_t tgt[MAX_TARGETS];
static void show_page(int p);
static void chat_select(uint32_t id, const char* name);

// lv_label_set_text_fmt goes through LVGL's own printf, which may lack floats: use the C library
static void label_fmt(lv_obj_t* l, const char* fmt, ...) {
  char b[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  lv_label_set_text(l, b);
}

static bool fresh(int64_t lastUs, int64_t now, int64_t maxUs) { return lastUs && now - lastUs < maxUs; }

static bool landscape(void) {
  return lv_display_get_horizontal_resolution(disp) > lv_display_get_vertical_resolution(disp);
}

// ---------- building blocks ----------

static lv_obj_t* box(lv_obj_t* parent) {
  lv_obj_t* o = lv_obj_create(parent);
  lv_obj_remove_style_all(o);
  lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
  return o;
}

static lv_obj_t* text(lv_obj_t* parent, const char* t, const lv_font_t* f, uint32_t color) {
  lv_obj_t* l = lv_label_create(parent);
  lv_label_set_text(l, t);
  lv_obj_set_style_text_font(l, f, 0);
  lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
  return l;
}

static lv_obj_t* make_tile(lv_obj_t* parent, const char* title, lv_obj_t** value, lv_obj_t** sub) {
  lv_obj_t* t = lv_obj_create(parent);
  lv_obj_set_style_bg_color(t, lv_color_hex(C_TILE), 0);
  lv_obj_set_style_border_color(t, lv_color_hex(C_LINE), 0);
  lv_obj_set_style_border_width(t, 2, 0);
  lv_obj_set_style_radius(t, 18, 0);
  lv_obj_set_style_pad_all(t, 16, 0);
  lv_obj_clear_flag(t, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_t* l = text(t, title, &lv_font_montserrat_28, C_DIM);
  lv_obj_align(l, LV_ALIGN_TOP_LEFT, 0, 0);
  *value = text(t, "--", &lv_font_montserrat_48, C_TEXT);
  lv_obj_align(*value, LV_ALIGN_CENTER, 0, 10);
  if(sub) {
    *sub = text(t, "", &lv_font_montserrat_20, C_DIM);
    lv_obj_align(*sub, LV_ALIGN_BOTTOM_MID, 0, 0);
  }
  return t;
}

static lv_obj_t* make_pill(lv_obj_t* parent) {
  lv_obj_t* p = text(parent, "", &lv_font_montserrat_16, C_BG);
  lv_obj_set_style_bg_opa(p, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(p, lv_color_hex(C_OFF), 0);
  lv_obj_set_style_radius(p, 14, 0);
  lv_obj_set_style_pad_hor(p, 10, 0);
  lv_obj_set_style_pad_ver(p, 4, 0);
  return p;
}

static void pill_set(lv_obj_t* p, uint32_t color, const char* t) {
  lv_obj_set_style_bg_color(p, lv_color_hex(color), 0);
  lv_label_set_text(p, t);
}

// 45.6512 -> "45°39.072' N"
static void fmt_coord(char* out, size_t n, double v, bool isLat) {
  char h = isLat ? (v >= 0 ? 'N' : 'S') : (v >= 0 ? 'E' : 'W');
  v = fabs(v);
  int d = (int)v;
  double m = (v - d) * 60.0;
  snprintf(out, n, isLat ? "%02d°%06.3f' %c" : "%03d°%06.3f' %c", d, m, h);
}

// ---------- pages ----------

static void kb_close(void);

static void show_page(int p) {
  page = p;
  for(int i = 0; i < PAGES; i++) {
    if(i == p) lv_obj_clear_flag(pages[i], LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(pages[i], LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_bg_color(navBtn[i], lv_color_hex(i == p ? C_LINE : C_TILE), 0);
  }
  kb_close();
  if(p == PAGE_CHART) chart_refresh();
  if(p == PAGE_WP) plan_page_refresh(true);
  if(p == PAGE_COMPASS) compass_refresh();
  if(p == PAGE_RADAR) radar_refresh();
  if(p == PAGE_CHAT) chatShownStamp = 0xFFFFFFFF;
}

static void nav_click(lv_event_t* e) { show_page((int)(intptr_t)lv_event_get_user_data(e)); }

void ui_show_chart_at(double lat, double lon) {
  show_page(PAGE_CHART);
  chart_center(lat, lon);
}

// The keyboard takes the lower part of the screen: the page shrinks above it (the line being written stays in
// sight) and the page bar goes away meanwhile
static int kbPage = -1;
static void kb_open(lv_obj_t* ta, lv_keyboard_mode_t mode) {
  if(!kb) return;
  lv_keyboard_set_mode(kb, mode);
  lv_keyboard_set_textarea(kb, ta);
  lv_obj_clear_flag(kb, LV_OBJ_FLAG_HIDDEN);
  lv_obj_update_layout(kb);
  kbPage = page;
  lv_obj_set_style_pad_bottom(pages[page], lv_obj_get_height(kb) + 10, 0);
  if(navBar) lv_obj_add_flag(navBar, LV_OBJ_FLAG_HIDDEN);
  lv_obj_update_layout(pages[page]);
  lv_obj_scroll_to_view_recursive(ta, LV_ANIM_OFF);
}
void ui_navbar_hide(void) {
  if(navBar) lv_obj_add_flag(navBar, LV_OBJ_FLAG_HIDDEN);
}
void ui_navbar_show(void) {
  if(navBar && kbPage < 0) lv_obj_clear_flag(navBar, LV_OBJ_FLAG_HIDDEN);
}
static void kb_close(void) {
  if(kb) lv_obj_add_flag(kb, LV_OBJ_FLAG_HIDDEN);
  if(kbPage >= 0 && kbPage < PAGES && pages[kbPage]) lv_obj_set_style_pad_bottom(pages[kbPage], kbPage == PAGE_CHART ? 0 : NAVBAR_H + 24, 0);
  kbPage = -1;
  if(navBar) lv_obj_clear_flag(navBar, LV_OBJ_FLAG_HIDDEN);
}

static void build_instruments(lv_obj_t* parent) {
  bool land = landscape();
  lv_obj_t* grid = box(parent);
  lv_obj_set_size(grid, LV_PCT(100), LV_PCT(100));
  lv_obj_set_style_pad_all(grid, 16, 0);
  static int32_t colsP[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
  static int32_t rowsP[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
  static int32_t colsL[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
  static int32_t rowsL[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
  lv_obj_set_grid_dsc_array(grid, land ? colsL : colsP, land ? rowsL : rowsP);
  lv_obj_set_style_pad_column(grid, 16, 0);
  lv_obj_set_style_pad_row(grid, 16, 0);
  struct { const char* t; lv_obj_t** v; lv_obj_t** s; } tiles[] = {
    {"VELOCITA'", &valSog, NULL}, {"ROTTA", &valCog, NULL}, {"PRUA", &valHdg, NULL},
    {"SBANDAMENTO", &valRoll, NULL}, {"ACCOSTATA", &valRot, NULL}, {"PACCHETTI LORA", &valLora, &subLora},
  };
  int ncol = land ? 3 : 2;
  for(int i = 0; i < 6; i++) {
    lv_obj_t* t = make_tile(grid, tiles[i].t, tiles[i].v, tiles[i].s);
    lv_obj_set_grid_cell(t, LV_GRID_ALIGN_STRETCH, i % ncol, 1, LV_GRID_ALIGN_STRETCH, i / ncol, 1);
  }
  lv_obj_t* pos = make_tile(grid, "POSIZIONE", &valLat, &subPos);
  lv_obj_set_grid_cell(pos, LV_GRID_ALIGN_STRETCH, 0, ncol, LV_GRID_ALIGN_STRETCH, land ? 2 : 3, 1);
  lv_obj_align(valLat, LV_ALIGN_LEFT_MID, 0, -14);
  valLon = text(pos, "--", &lv_font_montserrat_48, C_TEXT);
  lv_obj_align(valLon, LV_ALIGN_LEFT_MID, 0, 48);
  if(land) {  // the position on one line, there is room
    lv_obj_align(valLat, LV_ALIGN_LEFT_MID, 0, 16);
    lv_obj_align(valLon, LV_ALIGN_LEFT_MID, 420, 16);
  }
  lv_obj_align(subPos, LV_ALIGN_TOP_RIGHT, 0, 4);
}


// ---------- one boat: alarm off for it, write to it ----------
static uint32_t boatDlgId;
static char boatDlgName[NAV_NAME_LEN];

static void boat_dlg_close(lv_event_t* e) {
  if(boatDlg) lv_obj_delete_async(boatDlg);
  boatDlg = NULL;
}
static void boat_dlg_quiet(lv_event_t* e) {
  bool on = (bool)(intptr_t)lv_event_get_user_data(e);
  traffic_set_quiet(boatDlgId, on);
  boat_dlg_close(e);
}
static void boat_dlg_chat(lv_event_t* e) {
  boat_dlg_close(e);
  chat_select(boatDlgId, boatDlgName);
  show_page(PAGE_CHAT);
}
static lv_obj_t* dlg_button(lv_obj_t* parent, const char* t, uint32_t color, lv_event_cb_t cb, void* ud) {
  lv_obj_t* b = lv_button_create(parent);
  lv_obj_set_size(b, LV_PCT(100), 76);
  lv_obj_set_style_radius(b, 14, 0);
  lv_obj_set_style_bg_color(b, lv_color_hex(color), 0);
  lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
  lv_obj_center(text(b, t, &lv_font_montserrat_28, C_TEXT));
  return b;
}
static void boat_dialog(const target_t* t) {
  if(boatDlg) lv_obj_delete(boatDlg);
  boatDlgId = t->id;
  strncpy(boatDlgName, t->name, sizeof(boatDlgName) - 1);
  boatDlgName[sizeof(boatDlgName) - 1] = 0;
  boatDlg = lv_obj_create(lv_layer_top());
  lv_obj_remove_style_all(boatDlg);
  lv_obj_set_size(boatDlg, LV_PCT(100), LV_PCT(100));
  lv_obj_set_style_bg_color(boatDlg, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(boatDlg, LV_OPA_60, 0);
  lv_obj_add_flag(boatDlg, LV_OBJ_FLAG_CLICKABLE);  // nothing underneath gets the touches
  lv_obj_t* c = lv_obj_create(boatDlg);
  lv_obj_set_size(c, LV_PCT(80), LV_SIZE_CONTENT);
  lv_obj_center(c);
  lv_obj_set_style_bg_color(c, lv_color_hex(C_BG), 0);
  lv_obj_set_style_border_color(c, lv_color_hex(C_LINE), 0);
  lv_obj_set_style_radius(c, 18, 0);
  lv_obj_set_style_pad_all(c, 24, 0);
  lv_obj_set_style_pad_row(c, 16, 0);
  lv_obj_set_flex_flow(c, LV_FLEX_FLOW_COLUMN);
  lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
  char h[64];
  snprintf(h, sizeof(h), "%s%s", t->ais ? "AIS " : "", t->name);
  text(c, h, &lv_font_montserrat_28, C_TEXT);
  if(t->quiet) text(c, "Allarme spento per questa barca", &lv_font_montserrat_20, C_WARN);
  if(t->quiet) dlg_button(c, "Riattiva allarme", C_OK, boat_dlg_quiet, (void*)(intptr_t)false);
  else dlg_button(c, "Spegni allarme per questa barca", C_ALARM, boat_dlg_quiet, (void*)(intptr_t)true);
  if(!t->ais) dlg_button(c, "Scrivi messaggio", C_LINE, boat_dlg_chat, NULL);
  dlg_button(c, "Chiudi", C_TILE, boat_dlg_close, NULL);
}
static void boat_row_click(lv_event_t* e) {
  uint32_t row, col;
  lv_table_get_selected_cell(boatTable, &row, &col);
  if(row == LV_TABLE_CELL_NONE || row == 0 || (int)row > boatShownN) return;
  boat_dialog(&boatShown[row - 1]);
}

static void build_boats(lv_obj_t* parent) {
  lv_obj_set_style_pad_all(parent, 16, 0);
  boatTable = lv_table_create(parent);
  lv_obj_set_size(boatTable, LV_PCT(100), LV_PCT(100));
  lv_obj_set_style_bg_color(boatTable, lv_color_hex(C_BG), 0);
  lv_obj_set_style_border_width(boatTable, 0, 0);
  lv_obj_set_style_bg_color(boatTable, lv_color_hex(C_TILE), LV_PART_ITEMS);
  lv_obj_set_style_text_color(boatTable, lv_color_hex(C_TEXT), LV_PART_ITEMS);
  lv_obj_set_style_text_font(boatTable, &lv_font_montserrat_20, LV_PART_ITEMS);
  lv_obj_set_style_border_color(boatTable, lv_color_hex(C_LINE), LV_PART_ITEMS);
  lv_obj_set_style_pad_ver(boatTable, 14, LV_PART_ITEMS);
  int w = lv_display_get_horizontal_resolution(disp) - 40;
  static const char* head[] = {"Nome", "Dist nm", "Rlv", "Vel kn", "CPA nm", "TCPA"};
  static const int share[] = {28, 14, 12, 14, 16, 16};
  lv_table_set_column_count(boatTable, 6);
  for(int c = 0; c < 6; c++) {
    lv_table_set_column_width(boatTable, c, w * share[c] / 100);
    lv_table_set_cell_value(boatTable, 0, c, head[c]);
  }
  lv_table_set_row_count(boatTable, 1);
  lv_obj_add_event_cb(boatTable, boat_row_click, LV_EVENT_VALUE_CHANGED, NULL);
  boatEmpty = text(parent, "Nessuna barca ricevuta in LoRa", &lv_font_montserrat_28, C_DIM);
  lv_obj_center(boatEmpty);
}


// ---------- chat ----------

static const char* status_text(const chat_msg_t* m) {
  switch(m->status) {
    case MSG_PENDING: return "invio...";
    case MSG_SENT: return "inviato";
    case MSG_DELIVERED: return "ricevuto";
    case MSG_READ: return "letto";
    case MSG_NO_ANSWER: return "nessuna risposta";
    default: return "";
  }
}

static lv_obj_t* chatPeople;
static uint32_t chatSelId;
static char chatSelName[NAV_NAME_LEN];
static bool chatRedraw;

static void chat_send_click(lv_event_t* e) {
  const char* t = lv_textarea_get_text(chatTa);
  if(!t || !*t) return;
  // to the boat chosen on the left, by its id ("A tutti" is id 0)
  chat_send(chatSelId, chatSelId ? chatSelName : "", t);
  lv_textarea_set_text(chatTa, "");
  kb_close();
  chatShownStamp = 0xFFFFFFFF;
}

static void chat_ta_event(lv_event_t* e) {
  lv_event_code_t code = lv_event_get_code(e);
  if(code == LV_EVENT_FOCUSED || code == LV_EVENT_CLICKED) {
    kb_open(chatTa, LV_KEYBOARD_MODE_TEXT_LOWER);
  } else if(code == LV_EVENT_READY) {
    chat_send_click(e);
  } else if(code == LV_EVENT_CANCEL) {
    kb_close();
  }
}

static void chat_people_draw(void) {
  lv_obj_clean(chatPeople);
  for(int i = 0; i < chatToCount; i++) {
    lv_obj_t* b = lv_button_create(chatPeople);
    lv_obj_set_size(b, LV_PCT(100), 64);
    lv_obj_set_style_radius(b, 12, 0);
    bool sel = chatToIds[i] == chatSelId;
    lv_obj_set_style_bg_color(b, lv_color_hex(sel ? C_OK : C_TILE), 0);
    lv_obj_add_flag(b, LV_OBJ_FLAG_EVENT_BUBBLE);  // the click reaches the list
    char nm[NAV_NAME_LEN + 12];
    if(i == 0) strcpy(nm, "A tutti");
    else if(chatToNames[i][0]) snprintf(nm, sizeof(nm), "%s", chatToNames[i]);
    else snprintf(nm, sizeof(nm), "%08lX", (unsigned long)chatToIds[i]);
    lv_obj_t* l = text(b, nm, &lv_font_montserrat_20, sel ? C_BG : C_TEXT);
    lv_obj_center(l);
    lv_obj_set_user_data(b, (void*)(intptr_t)i);
  }
}

static void chat_person_click(lv_event_t* e) {
  lv_obj_t* b = lv_event_get_target(e);
  if(lv_obj_get_parent(b) != chatPeople) return;
  int i = (int)(intptr_t)lv_obj_get_user_data(b);
  if(i < 0 || i >= chatToCount) return;
  chat_select(chatToIds[i], chatToNames[i]);
  chat_people_draw();
}

static void build_chat(lv_obj_t* parent) {
  lv_obj_set_style_pad_all(parent, 12, 0);
  lv_obj_set_flex_flow(parent, LV_FLEX_FLOW_ROW);
  lv_obj_set_style_pad_column(parent, 12, 0);
  // Left: who to write to
  chatPeople = lv_obj_create(parent);
  lv_obj_remove_style_all(chatPeople);
  lv_obj_set_size(chatPeople, landscape() ? 280 : 220, LV_PCT(100));
  lv_obj_set_flex_flow(chatPeople, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(chatPeople, 8, 0);
  lv_obj_add_flag(chatPeople, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_event_cb(chatPeople, chat_person_click, LV_EVENT_CLICKED, NULL);
  // Right: messages and the line to write in
  lv_obj_t* right = box(parent);
  lv_obj_set_height(right, LV_PCT(100));
  lv_obj_set_flex_grow(right, 1);
  lv_obj_set_flex_flow(right, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(right, 10, 0);
  chatList = lv_obj_create(right);
  lv_obj_remove_style_all(chatList);
  lv_obj_set_width(chatList, LV_PCT(100));
  lv_obj_set_flex_grow(chatList, 1);
  lv_obj_set_flex_flow(chatList, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(chatList, 10, 0);
  lv_obj_add_flag(chatList, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_t* row = box(right);
  lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_column(row, 10, 0);
  chatTa = lv_textarea_create(row);
  lv_textarea_set_one_line(chatTa, true);
  lv_textarea_set_max_length(chatTa, MSG_TEXT_LEN - 1);
  lv_textarea_set_placeholder_text(chatTa, "Messaggio");
  lv_obj_set_flex_grow(chatTa, 1);
  lv_obj_set_style_text_font(chatTa, &lv_font_montserrat_28, 0);
  lv_obj_add_event_cb(chatTa, chat_ta_event, LV_EVENT_ALL, NULL);
  lv_obj_t* b = lv_button_create(row);
  lv_obj_set_size(b, 110, 64);
  lv_obj_set_style_bg_color(b, lv_color_hex(C_OK), 0);
  lv_obj_add_event_cb(b, chat_send_click, LV_EVENT_CLICKED, NULL);
  lv_obj_center(text(b, LV_SYMBOL_UPLOAD, &lv_font_montserrat_28, C_BG));
  chatToCount = 1;
  chatToIds[0] = 0;
  strcpy(chatToNames[0], "");
  chat_people_draw();
  chatShownStamp = 0xFFFFFFFF;
}

// Recipients: everybody, then the LoRa boats heard now and whoever wrote to us. The list keeps its order (new
// ones at the end) and is redrawn only when someone comes or goes, so a touch on a name is never lost to a
// redraw; the chosen boat stays chosen even when it is not heard for a while, so a message meant for one
// boat never goes to everybody by itself.
static void chat_select(uint32_t id, const char* name) {
  chatSelId = id;
  strncpy(chatSelName, name ? name : "", sizeof(chatSelName) - 1);
  chatSelName[sizeof(chatSelName) - 1] = 0;
  chatRedraw = true;  // the highlight moves at the next refresh of the chat page
}

static void chat_update_recipients(int n) {
  uint32_t ids[MAX_TARGETS + 1];
  char names[MAX_TARGETS + 1][NAV_NAME_LEN];
  int k = 1;
  ids[0] = 0;
  names[0][0] = 0;
  #define ADD_PEER(pid, pname) do { \
    uint32_t _id = (pid); int _j = 1; \
    if(!_id || k > MAX_TARGETS) break; \
    while(_j < k && ids[_j] != _id) _j++; \
    if(_j < k) { if((pname)[0]) strncpy(names[_j], (pname), NAV_NAME_LEN - 1); break; } \
    ids[k] = _id; strncpy(names[k], (pname), NAV_NAME_LEN - 1); names[k][NAV_NAME_LEN - 1] = 0; k++; \
  } while(0)
  int nm = chat_copy(chatBuf, 30);
  // who is still there, in the order already shown
  for(int j = 1; j < chatToCount; j++) {
    uint32_t id = chatToIds[j];
    bool keep = id == chatSelId;
    for(int i = 0; i < n && !keep; i++) keep = !tgt[i].ais && tgt[i].id == id;
    for(int i = 0; i < nm && !keep; i++) keep = !chatBuf[i].toAll && chatBuf[i].peer == id;
    if(keep) ADD_PEER(id, chatToNames[j]);
  }
  if(chatSelId) ADD_PEER(chatSelId, chatSelName);
  for(int i = 0; i < n; i++) if(!tgt[i].ais) ADD_PEER(tgt[i].id, tgt[i].name);  // AIS ships do not get our chat
  for(int i = nm - 1; i >= 0; i--) if(!chatBuf[i].toAll) ADD_PEER(chatBuf[i].peer, chatBuf[i].peerName);
  #undef ADD_PEER
  // names from the boats heard now
  for(int j = 1; j < k; j++)
    for(int i = 0; i < n; i++) if(!tgt[i].ais && tgt[i].id == ids[j] && tgt[i].name[0]) memcpy(names[j], tgt[i].name, NAV_NAME_LEN);
  bool same = k == chatToCount;
  for(int j = 0; same && j < k; j++) same = ids[j] == chatToIds[j] && !strcmp(names[j], chatToNames[j]);
  if(same && !chatRedraw) return;
  chatRedraw = false;
  memcpy(chatToIds, ids, sizeof(ids[0]) * k);
  memcpy(chatToNames, names, sizeof(names[0]) * k);
  chatToCount = k;
  chat_people_draw();
}

static void refresh_chat(int nTargets) {
  chat_update_recipients(nTargets);
  if(chat_unread()) chat_mark_all_read();
  uint32_t st = chat_stamp();
  if(st == chatShownStamp) return;
  chatShownStamp = st;
  lv_obj_clean(chatList);
  int n = chat_copy(chatBuf, 30);
  int64_t now = esp_timer_get_time();
  if(!n) {
    lv_obj_t* l = text(chatList, "Nessun messaggio. Scriva qui sotto: \"A tutti\" o a una barca ricevuta in LoRa.", &lv_font_montserrat_20, C_DIM);
    lv_obj_set_width(l, LV_PCT(100));
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
  }
  for(int i = 0; i < n; i++) {
    const chat_msg_t* m = &chatBuf[i];
    lv_obj_t* bub = lv_obj_create(chatList);
    lv_obj_set_width(bub, LV_PCT(80));
    lv_obj_set_height(bub, LV_SIZE_CONTENT);
    lv_obj_set_style_radius(bub, 16, 0);
    lv_obj_set_style_border_width(bub, 0, 0);
    lv_obj_set_style_pad_all(bub, 12, 0);
    lv_obj_set_style_bg_color(bub, lv_color_hex(m->mine ? 0x1D4D3A : C_TILE), 0);
    lv_obj_clear_flag(bub, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(bub, LV_FLEX_FLOW_COLUMN);
    if(m->mine) lv_obj_set_style_margin_left(bub, lv_obj_get_width(chatList) / 5, 0);  // ours on the right
    char h[128];
    int mins = (int)((now - m->us) / 60000000);
    char age[24];
    if(mins < 1) strcpy(age, "ora"); else snprintf(age, sizeof(age), "%d min fa", mins);
    if(m->mine) snprintf(h, sizeof(h), "Io -> %s   %s   %s", m->toAll ? "tutti" : m->peerName, age, status_text(m));
    else snprintf(h, sizeof(h), "%s%s   %s", m->peerName, m->toAll ? " -> tutti" : " -> me", age);
    text(bub, h, &lv_font_montserrat_20, C_DIM);
    lv_obj_t* t = text(bub, m->text, &lv_font_montserrat_28, C_TEXT);
    lv_obj_set_width(t, LV_PCT(100));
    lv_label_set_long_mode(t, LV_LABEL_LONG_WRAP);
  }
  lv_obj_update_layout(chatList);
  lv_obj_scroll_to_y(chatList, LV_COORD_MAX, LV_ANIM_OFF);
}

// ---------- settings ----------

enum { F_NAME, F_SSID, F_PASS, F_AISHOST, F_AISPORT, F_GPSHOST, F_GPSPORT };
static lv_obj_t* netInfo;

// The boat's systems and network: changes wait in "pend" until Salva
static nav_settings_t pend;
static lv_obj_t *lblSave, *rowGpsHost;
static void mark_dirty(void) {
  if(!lblSave) return;
  lv_label_set_text(lblSave, "Modifiche non salvate: premere Salva");
  lv_obj_set_style_text_color(lblSave, lv_color_hex(C_WARN), 0);
}

static void field_save(lv_obj_t* ta, int f) {
  const char* t = lv_textarea_get_text(ta);
  if(f == F_NAME) {
    nav_settings_t s = settings_get();
    if(!strcmp(s.name, t)) return;
    strncpy(s.name, t, NAV_NAME_LEN - 1);
    s.name[NAV_NAME_LEN - 1] = '\0';
    settings_set(&s);
    return;
  }
  nav_settings_t old = pend;
  switch(f) {
    case F_SSID: strncpy(pend.wifiSsid, t, sizeof(pend.wifiSsid) - 1); break;
    case F_PASS: strncpy(pend.wifiPass, t, sizeof(pend.wifiPass) - 1); break;
    case F_AISHOST: strncpy(pend.aisHost, t, sizeof(pend.aisHost) - 1); break;
    case F_AISPORT: pend.aisPort = (uint16_t)atoi(t); break;
    case F_GPSHOST: strncpy(pend.gpsHost, t, sizeof(pend.gpsHost) - 1); break;
    case F_GPSPORT: pend.gpsPort = (uint16_t)atoi(t); break;
  }
  if(memcmp(&old, &pend, sizeof(pend))) mark_dirty();
}

// Every text field of Options: the keyboard opens on it, the value is kept when the keyboard closes
static void field_event(lv_event_t* e) {
  lv_event_code_t code = lv_event_get_code(e);
  lv_obj_t* ta = lv_event_get_target(e);
  int f = (int)(intptr_t)lv_event_get_user_data(e);
  if(code == LV_EVENT_FOCUSED || code == LV_EVENT_CLICKED) {
    kb_open(ta, (f == F_AISPORT || f == F_GPSPORT) ? LV_KEYBOARD_MODE_NUMBER : LV_KEYBOARD_MODE_TEXT_LOWER);
  } else if(code == LV_EVENT_READY || code == LV_EVENT_CANCEL) {
    field_save(ta, f);
    kb_close();
  } else if(code == LV_EVENT_DEFOCUSED) {
    field_save(ta, f);
  }
}

static lv_obj_t* field(lv_obj_t* row, int f, const char* value, const char* placeholder, bool password) {
  lv_obj_t* ta = lv_textarea_create(row);
  lv_textarea_set_one_line(ta, true);
  lv_textarea_set_text(ta, value);
  lv_textarea_set_placeholder_text(ta, placeholder);
  if(password) lv_textarea_set_password_mode(ta, true);
  lv_obj_set_width(ta, 400);
  lv_obj_set_style_text_font(ta, &lv_font_montserrat_28, 0);
  lv_obj_add_event_cb(ta, field_event, LV_EVENT_ALL, (void*)(intptr_t)f);
  return ta;
}

static void check_event(lv_event_t* e) {
  bool on = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
  switch((int)(intptr_t)lv_event_get_user_data(e)) {
    case 0: pend.useHeltec = on; break;
    case 1: pend.useCompass = on; break;
    case 2: pend.useNetGps = on; break;
    case 3: pend.useAis = on; break;
  }
  mark_dirty();
}

static void proto_event(lv_event_t* e) {
  pend.netGpsTcp = lv_dropdown_get_selected(lv_event_get_target(e)) ? 1 : 0;
  if(rowGpsHost) {
    if(pend.netGpsTcp) lv_obj_clear_flag(rowGpsHost, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(rowGpsHost, LV_OBJ_FLAG_HIDDEN);
  }
  mark_dirty();
}

static void save_event(lv_event_t* e) {
  kb_close();
  nav_settings_t s = settings_get();
  bool net = strcmp(s.wifiSsid, pend.wifiSsid) || strcmp(s.wifiPass, pend.wifiPass);
  s.useHeltec = pend.useHeltec;
  s.useCompass = pend.useCompass;
  s.useNetGps = pend.useNetGps;
  s.useAis = pend.useAis;
  s.netGpsTcp = pend.netGpsTcp;
  memcpy(s.wifiSsid, pend.wifiSsid, sizeof(s.wifiSsid));
  memcpy(s.wifiPass, pend.wifiPass, sizeof(s.wifiPass));
  memcpy(s.aisHost, pend.aisHost, sizeof(s.aisHost));
  memcpy(s.gpsHost, pend.gpsHost, sizeof(s.gpsHost));
  s.aisPort = pend.aisPort;
  s.gpsPort = pend.gpsPort;
  settings_set(&s);
  (void)net;
  net_restart();  // the connections again, with the new choices
  lv_label_set_text(lblSave, LV_SYMBOL_OK " Salvato");
  lv_obj_set_style_text_color(lblSave, lv_color_hex(C_OK), 0);
}

static void share_event(lv_event_t* e) {
  nav_settings_t s = settings_get();
  s.share = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
  settings_set(&s);
}

static void profile_event(lv_event_t* e) {
  nav_settings_t s = settings_get();
  s.alarmProfile = lv_dropdown_get_selected(lv_event_get_target(e));
  settings_set(&s);
}

static void range_event(lv_event_t* e) {
  static const uint8_t r[] = {3, 6, 12, 0};
  nav_settings_t s = settings_get();
  s.alarmRangeNm = r[lv_dropdown_get_selected(lv_event_get_target(e)) & 3];
  settings_set(&s);
}

static void bright_event(lv_event_t* e) {
  nav_settings_t s = settings_get();
  s.brightness = lv_slider_get_value(lv_event_get_target(e));
  bsp_display_brightness_set(s.brightness);
  if(lv_event_get_code(e) == LV_EVENT_RELEASED) settings_set(&s);
}

static void sound_on_event(lv_event_t* e) {
  nav_settings_t s = settings_get();
  s.soundOn = lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED);
  settings_set(&s);
}
static void volume_event(lv_event_t* e) {
  if(lv_event_get_code(e) != LV_EVENT_RELEASED) return;
  nav_settings_t s = settings_get();
  s.volume = lv_slider_get_value(lv_event_get_target(e));
  settings_set(&s);
  sound_test();
}
static void sound_test_event(lv_event_t* e) { sound_test(); }

static void build(void);

static void apply_rotation(void) {
  static const lv_display_rotation_t rot[] = {LV_DISPLAY_ROTATION_0, LV_DISPLAY_ROTATION_270, LV_DISPLAY_ROTATION_90};
  lv_display_set_rotation(disp, rot[settings_get().rotation % 3]);
}

static void rebuild_async(void* arg) {
  apply_rotation();
  kb = NULL;
  navBar = NULL;
  kbPage = -1;
  lblSave = rowGpsHost = NULL;
  plan_ui_reset();
  lv_obj_clean(lv_layer_top());
  lv_obj_clean(lv_screen_active());
  page = PAGE_SETUP;
  build();
}

static void rot_event(lv_event_t* e) {
  nav_settings_t s = settings_get();
  uint8_t r = (uint8_t)(intptr_t)lv_event_get_user_data(e);
  if(r == s.rotation) return;
  s.rotation = r;
  settings_set(&s);
  lv_async_call(rebuild_async, NULL);
}

static lv_obj_t* setup_row(lv_obj_t* parent, const char* label) {
  lv_obj_t* row = box(parent);
  lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW_WRAP);
  lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_column(row, 16, 0);
  lv_obj_set_style_pad_row(row, 10, 0);
  lv_obj_t* l = text(row, label, &lv_font_montserrat_28, C_DIM);
  lv_obj_set_width(l, 300);
  return row;
}

// A system of the boat: its tick and name, then its fields on the same line
static lv_obj_t* sys_row(lv_obj_t* parent, const char* name, bool on, int which) {
  lv_obj_t* row = box(parent);
  lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW_WRAP);
  lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_column(row, 16, 0);
  lv_obj_set_style_pad_row(row, 10, 0);
  lv_obj_t* cb = lv_checkbox_create(row);
  lv_checkbox_set_text(cb, name);
  lv_obj_set_width(cb, 340);
  lv_obj_set_style_text_font(cb, &lv_font_montserrat_28, 0);
  lv_obj_set_style_text_color(cb, lv_color_hex(C_TEXT), 0);
  lv_obj_set_style_pad_all(cb, 6, LV_PART_INDICATOR);
  lv_obj_set_style_border_color(cb, lv_color_hex(C_DIM), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(cb, lv_color_hex(C_OK), LV_PART_INDICATOR | LV_STATE_CHECKED);
  lv_obj_set_style_border_color(cb, lv_color_hex(C_OK), LV_PART_INDICATOR | LV_STATE_CHECKED);
  if(on) lv_obj_add_state(cb, LV_STATE_CHECKED);
  lv_obj_add_event_cb(cb, check_event, LV_EVENT_VALUE_CHANGED, (void*)(intptr_t)which);
  return row;
}

static void style_dropdown(lv_obj_t* d) {
  lv_obj_set_width(d, 400);
  lv_obj_set_style_text_font(d, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_font(lv_dropdown_get_list(d), &lv_font_montserrat_20, 0);
}

static void build_setup(lv_obj_t* parent) {
  nav_settings_t s = settings_get();
  lv_obj_t* col = lv_obj_create(parent);
  lv_obj_remove_style_all(col);
  lv_obj_set_size(col, LV_PCT(100), LV_PCT(100));
  lv_obj_set_style_pad_all(col, 24, 0);
  lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(col, 26, 0);
  lv_obj_add_flag(col, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* r = setup_row(col, "Nome della barca");
  char name[NAV_NAME_LEN];
  settings_boat_name(name);
  taName = field(r, F_NAME, s.name, name, false);
  lv_textarea_set_max_length(taName, NAV_NAME_LEN - 1);

  r = setup_row(col, "Trasmetti la posizione");
  lv_obj_t* sw = lv_switch_create(r);
  lv_obj_set_size(sw, 100, 50);
  if(s.share) lv_obj_add_state(sw, LV_STATE_CHECKED);
  lv_obj_add_event_cb(sw, share_event, LV_EVENT_VALUE_CHANGED, NULL);

  r = setup_row(col, "Allarme collisione");
  lv_obj_t* d = lv_dropdown_create(r);
  {
    char opts[200];
    snprintf(opts, sizeof(opts), "Porto: 0,05 nm, 2 min\nCosta: 0,1 nm, 5 min\nMare aperto: 0,5 nm, 10 min\nNotte: 1 nm, 20 min\n"
             "Personalizzato: %.2f nm, %d min", s.alarmCpaNm, s.alarmTcpaMin);
    lv_dropdown_set_options(d, opts);
  }
  lv_dropdown_set_selected(d, s.alarmProfile);
  style_dropdown(d);
  lv_obj_add_event_cb(d, profile_event, LV_EVENT_VALUE_CHANGED, NULL);

  r = setup_row(col, "Raggio dell'allarme");
  d = lv_dropdown_create(r);
  lv_dropdown_set_options(d, "3 nm\n6 nm\n12 nm\nNessun limite");
  lv_dropdown_set_selected(d, s.alarmRangeNm == 6 ? 1 : s.alarmRangeNm == 12 ? 2 : s.alarmRangeNm == 0 ? 3 : 0);
  style_dropdown(d);
  lv_obj_add_event_cb(d, range_event, LV_EVENT_VALUE_CHANGED, NULL);

  r = setup_row(col, "Orientamento");
  static const char* rotNames[] = {"Verticale", "Orizzontale\n(girato a sinistra)", "Orizzontale\n(girato a destra)"};
  for(int i = 0; i < 3; i++) {
    lv_obj_t* b = lv_button_create(r);
    lv_obj_set_style_bg_color(b, lv_color_hex(i == s.rotation ? C_OK : C_TILE), 0);
    lv_obj_add_event_cb(b, rot_event, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    lv_obj_t* l = text(b, rotNames[i], &lv_font_montserrat_20, i == s.rotation ? C_BG : C_TEXT);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(l);
  }

  pend = s;
  lv_obj_t* hdr = text(col, "Sistemi collegati", &lv_font_montserrat_28, C_TEXT);
  lv_obj_set_style_pad_top(hdr, 10, 0);
  lv_obj_t* sysBox = box(col);
  lv_obj_set_size(sysBox, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(sysBox, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(sysBox, 18, 0);
  lv_obj_set_style_pad_all(sysBox, 18, 0);
  lv_obj_set_style_bg_color(sysBox, lv_color_hex(C_TILE), 0);
  lv_obj_set_style_bg_opa(sysBox, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(sysBox, 16, 0);
  char num[8];
  // Heltec, compass: a tick each
  r = sys_row(sysBox, "Heltec V4 (LoRa e GPS)", pend.useHeltec, 0);
  text(r, "USB-A o pin GPIO4/5", &lv_font_montserrat_20, C_DIM);
  r = sys_row(sysBox, "Bussola / giroscopio", pend.useCompass, 1);
  text(r, "arriva dalla Heltec (ESP-NOW o USB)", &lv_font_montserrat_20, C_DIM);
  // Boat WiFi: name and password on one line
  r = setup_row(sysBox, "WiFi di bordo");
  lv_obj_set_width(lv_obj_get_child(r, 0), 340);
  lv_obj_set_width(field(r, F_SSID, pend.wifiSsid, "nome rete", false), 300);
  lv_obj_set_width(field(r, F_PASS, pend.wifiPass, "password", true), 300);
  // Router GPS: tick, UDP/TCP, (host), port
  r = sys_row(sysBox, "GPS della rete di bordo", pend.useNetGps, 2);
  lv_obj_t* dp = lv_dropdown_create(r);
  lv_dropdown_set_options(dp, "UDP\nTCP");
  lv_dropdown_set_selected(dp, pend.netGpsTcp);
  lv_obj_set_width(dp, 130);
  lv_obj_set_style_text_font(dp, &lv_font_montserrat_20, 0);
  lv_obj_set_style_text_font(lv_dropdown_get_list(dp), &lv_font_montserrat_20, 0);
  lv_obj_add_event_cb(dp, proto_event, LV_EVENT_VALUE_CHANGED, NULL);
  text(r, "porta", &lv_font_montserrat_20, C_DIM);
  snprintf(num, sizeof(num), "%u", pend.gpsPort);
  lv_obj_set_width(field(r, F_GPSPORT, num, "10110", false), 150);
  rowGpsHost = setup_row(sysBox, "   indirizzo (TCP)");
  lv_obj_set_width(lv_obj_get_child(rowGpsHost, 0), 340);
  lv_obj_set_width(field(rowGpsHost, F_GPSHOST, pend.gpsHost, "es. 192.168.1.2", false), 300);
  if(!pend.netGpsTcp) lv_obj_add_flag(rowGpsHost, LV_OBJ_FLAG_HIDDEN);
  // AIS: tick, address, port
  r = sys_row(sysBox, "Ricevitore AIS (TCP)", pend.useAis, 3);
  lv_obj_set_width(field(r, F_AISHOST, pend.aisHost, "192.168.1.100", false), 300);
  text(r, "porta", &lv_font_montserrat_20, C_DIM);
  snprintf(num, sizeof(num), "%u", pend.aisPort);
  lv_obj_set_width(field(r, F_AISPORT, num, "2000", false), 150);
  // Save
  r = box(sysBox);
  lv_obj_set_size(r, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_flex_flow(r, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_column(r, 24, 0);
  lv_obj_t* bs = lv_button_create(r);
  lv_obj_set_size(bs, 220, 70);
  lv_obj_set_style_bg_color(bs, lv_color_hex(C_OK), 0);
  lv_obj_set_style_radius(bs, 14, 0);
  lv_obj_add_event_cb(bs, save_event, LV_EVENT_CLICKED, NULL);
  lv_obj_t* bl = text(bs, LV_SYMBOL_SAVE " Salva", &lv_font_montserrat_28, C_BG);
  lv_obj_center(bl);
  lblSave = text(r, "", &lv_font_montserrat_20, C_DIM);
  lv_obj_set_flex_grow(lblSave, 1);
  lv_label_set_long_mode(lblSave, LV_LABEL_LONG_WRAP);
  netInfo = text(col, "", &lv_font_montserrat_20, C_DIM);
  lv_obj_set_width(netInfo, LV_PCT(100));
  lv_label_set_long_mode(netInfo, LV_LABEL_LONG_WRAP);

  r = setup_row(col, "Allarmi sonori");
  lv_obj_t* ssw = lv_switch_create(r);
  lv_obj_set_size(ssw, 90, 46);
  if(s.soundOn) lv_obj_add_state(ssw, LV_STATE_CHECKED);
  lv_obj_add_event_cb(ssw, sound_on_event, LV_EVENT_VALUE_CHANGED, NULL);
  lv_obj_t* tb = lv_button_create(r);
  lv_obj_set_size(tb, 150, 60);
  lv_obj_set_style_radius(tb, 14, 0);
  lv_obj_set_style_bg_color(tb, lv_color_hex(C_TILE), 0);
  lv_obj_add_event_cb(tb, sound_test_event, LV_EVENT_CLICKED, NULL);
  lv_obj_center(text(tb, LV_SYMBOL_AUDIO " Prova", &lv_font_montserrat_20, C_TEXT));
  r = setup_row(col, "Volume");
  lv_obj_t* vs = lv_slider_create(r);
  lv_obj_set_width(vs, 400);
  lv_slider_set_range(vs, 20, 100);
  lv_slider_set_value(vs, s.volume, LV_ANIM_OFF);
  lv_obj_add_event_cb(vs, volume_event, LV_EVENT_RELEASED, NULL);

  r = setup_row(col, "Luminosita'");
  lv_obj_t* sl = lv_slider_create(r);
  lv_obj_set_width(sl, 400);
  lv_slider_set_range(sl, 10, 100);
  lv_slider_set_value(sl, s.brightness, LV_ANIM_OFF);
  lv_obj_add_event_cb(sl, bright_event, LV_EVENT_VALUE_CHANGED, NULL);
  lv_obj_add_event_cb(sl, bright_event, LV_EVENT_RELEASED, NULL);

  lblFoot = text(col, "", &lv_font_montserrat_20, C_TEXT);
  lv_obj_set_width(lblFoot, LV_PCT(100));
  lv_label_set_long_mode(lblFoot, LV_LABEL_LONG_WRAP);
  lv_obj_t* info = text(col, "", &lv_font_montserrat_20, C_DIM);
  lv_label_set_text(info, "Carte: microSD, cartella /tiles/z/x/y.jpg (le stesse del nodo Heltec e del T-Deck).\n"
                          "Heltec V4 con il firmware modem: porta USB-A, oppure pin GPIO4 (TX) e GPIO5 (RX).");
  lv_obj_set_width(info, LV_PCT(100));
  lv_label_set_long_mode(info, LV_LABEL_LONG_WRAP);

  kb = lv_keyboard_create(lv_layer_top());
  lv_obj_set_size(kb, LV_PCT(100), LV_PCT(40));
  lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, 0);
  lv_obj_add_flag(kb, LV_OBJ_FLAG_HIDDEN);
}

// ---------- alarm banner ----------

static void mute_click(lv_event_t* e) {
  traffic_mute_alarms();
  lv_obj_add_flag(alarmBar, LV_OBJ_FLAG_HIDDEN);
}

static void build_alarm(void) {
  alarmBar = lv_obj_create(lv_layer_top());
  lv_obj_set_size(alarmBar, LV_PCT(96), LV_SIZE_CONTENT);
  lv_obj_align(alarmBar, LV_ALIGN_TOP_MID, 0, 12);
  lv_obj_set_style_bg_color(alarmBar, lv_color_hex(C_ALARM), 0);
  lv_obj_set_style_border_width(alarmBar, 0, 0);
  lv_obj_set_style_radius(alarmBar, 18, 0);
  lv_obj_set_style_pad_all(alarmBar, 18, 0);
  lv_obj_clear_flag(alarmBar, LV_OBJ_FLAG_SCROLLABLE);
  alarmText = text(alarmBar, "", &lv_font_montserrat_28, 0xFFFFFF);
  lv_obj_set_width(alarmText, LV_PCT(70));
  lv_label_set_long_mode(alarmText, LV_LABEL_LONG_WRAP);
  lv_obj_align(alarmText, LV_ALIGN_LEFT_MID, 0, 0);
  lv_obj_t* b = lv_button_create(alarmBar);
  lv_obj_set_style_bg_color(b, lv_color_hex(0x7F1D1D), 0);
  lv_obj_align(b, LV_ALIGN_RIGHT_MID, 0, 0);
  lv_obj_add_event_cb(b, mute_click, LV_EVENT_CLICKED, NULL);
  lv_obj_t* l = text(b, "Tacita 10 min", &lv_font_montserrat_20, 0xFFFFFF);
  lv_obj_center(l);
  lv_obj_add_flag(alarmBar, LV_OBJ_FLAG_HIDDEN);
}


// ---------- man overboard ----------
// A red button floating over every page; it can be dragged anywhere. Held down (without moving it) it marks the
// man overboard point: the chart is shown, following the boat, with the bearing and distance to the point.

static void mob_event(lv_event_t* e) {
  lv_event_code_t code = lv_event_get_code(e);
  if(code == LV_EVENT_PRESSED) {
    mobMoved = 0;
  } else if(code == LV_EVENT_PRESSING) {
    lv_point_t v;
    lv_indev_get_vect(lv_indev_active(), &v);
    mobMoved += LV_ABS(v.x) + LV_ABS(v.y);
    if(mobMoved > 12) {
      int32_t x = lv_obj_get_x(mobBtn) + v.x, y = lv_obj_get_y(mobBtn) + v.y;
      int32_t W = lv_display_get_horizontal_resolution(disp), H = lv_display_get_vertical_resolution(disp);
      x = LV_CLAMP(0, x, W - lv_obj_get_width(mobBtn));
      y = LV_CLAMP(0, y, H - lv_obj_get_height(mobBtn));
      lv_obj_set_pos(mobBtn, x, y);
    }
  } else if(code == LV_EVENT_LONG_PRESSED) {
    if(mobMoved > 12) return;
    mob_set();
    if(g_mob.active) {
      show_page(PAGE_CHART);
      chart_follow();
    }
  }
}

static void mob_cancel(lv_event_t* e) { mob_clear(); lv_obj_add_flag(mobBar, LV_OBJ_FLAG_HIDDEN); }

static void build_mob(void) {
  mobBtn = lv_button_create(lv_layer_top());
  lv_obj_set_size(mobBtn, 96, 96);
  lv_obj_set_style_radius(mobBtn, 48, 0);
  lv_obj_set_style_bg_color(mobBtn, lv_color_hex(C_ALARM), 0);
  lv_obj_set_style_border_color(mobBtn, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_style_border_width(mobBtn, 3, 0);
  lv_obj_set_pos(mobBtn, 20, lv_display_get_vertical_resolution(disp) - NAVBAR_H - 140);
  lv_obj_add_event_cb(mobBtn, mob_event, LV_EVENT_ALL, NULL);
  lv_obj_center(text(mobBtn, "MOB", &lv_font_montserrat_28, 0xFFFFFF));

  mobBar = lv_obj_create(lv_layer_top());
  lv_obj_set_size(mobBar, LV_PCT(96), LV_SIZE_CONTENT);
  lv_obj_align(mobBar, LV_ALIGN_TOP_MID, 0, 110);
  lv_obj_set_style_bg_color(mobBar, lv_color_hex(0x7F1D1D), 0);
  lv_obj_set_style_border_color(mobBar, lv_color_hex(C_ALARM), 0);
  lv_obj_set_style_border_width(mobBar, 3, 0);
  lv_obj_set_style_radius(mobBar, 18, 0);
  lv_obj_set_style_pad_all(mobBar, 16, 0);
  lv_obj_clear_flag(mobBar, LV_OBJ_FLAG_SCROLLABLE);
  mobText = text(mobBar, "", &lv_font_montserrat_28, 0xFFFFFF);
  lv_obj_align(mobText, LV_ALIGN_LEFT_MID, 0, 0);
  lv_obj_t* b = lv_button_create(mobBar);
  lv_obj_set_style_bg_color(b, lv_color_hex(C_ALARM), 0);
  lv_obj_align(b, LV_ALIGN_RIGHT_MID, 0, 0);
  lv_obj_add_event_cb(b, mob_cancel, LV_EVENT_LONG_PRESSED, NULL);
  lv_obj_center(text(b, "Annulla (tieni)", &lv_font_montserrat_20, 0xFFFFFF));
  lv_obj_add_flag(mobBar, LV_OBJ_FLAG_HIDDEN);
}

static void refresh_mob(const nav_state_t* s, int64_t now) {
  if(!g_mob.active) { lv_obj_add_flag(mobBar, LV_OBJ_FLAG_HIDDEN); return; }
  int sec = (int)((now - g_mob.us) / 1000000);
  if(s->gpsFix)
    label_fmt(mobText, "UOMO A MARE  %03d°  %.0f m  da %d:%02d", (int)lround(nav_bearing(s->lat, s->lon, g_mob.lat, g_mob.lon)) % 360,
              nav_dist_nm(s->lat, s->lon, g_mob.lat, g_mob.lon) * 1852.0, sec / 60, sec % 60);
  else
    label_fmt(mobText, "UOMO A MARE  da %d:%02d  (GPS senza fix)", sec / 60, sec % 60);
  lv_obj_clear_flag(mobBar, LV_OBJ_FLAG_HIDDEN);
}

// ---------- refresh, 4 times a second ----------

static void refresh_status(const nav_state_t* s, int64_t now) {
  if(s->utcValid) label_fmt(lblClock, "%02d:%02d:%02d UTC", s->utcH, s->utcM, s->utcS);
  char b[48];
  if(s->modemReady) { snprintf(b, sizeof(b), "LoRa %s", s->modemVia); pill_set(pillLora, C_OK, b); }
  else if(s->modemLastUs) pill_set(pillLora, C_WARN, "LoRa ?");
  else pill_set(pillLora, C_OFF, "LoRa: nessun modem");
  bool gpsOn = fresh(s->gpsLastUs, now, 5000000);
  if(gpsOn && s->gpsFix) { snprintf(b, sizeof(b), "GPS %d sat", s->sats); pill_set(pillGps, C_OK, b); }
  else if(gpsOn) pill_set(pillGps, C_WARN, "GPS senza fix");
  else pill_set(pillGps, C_OFF, "GPS");
  bool imuOn = fresh(s->imuLastUs, now, 3000000);
  if(imuOn && s->hdgValid) { snprintf(b, sizeof(b), "Bussola cal %d", s->imuCal); pill_set(pillImu, s->imuCal >= 2 ? C_OK : C_WARN, b); }
  else if(imuOn) pill_set(pillImu, C_WARN, "Bussola senza prua");
  else pill_set(pillImu, C_OFF, "Bussola");
  if(s->sdOk) { snprintf(b, sizeof(b), "SD %lu", (unsigned long)s->boxLines); pill_set(pillSd, C_OK, b); }
  else pill_set(pillSd, C_OFF, "SD assente");
  char name[NAV_NAME_LEN];
  settings_boat_name(name);
  if(s->modemReady)
    label_fmt(lblFoot, "Barca %s\nModem %s via %s, nodo %08lX, %.3f MHz, %lu pacchetti trasmessi\nNavigate Core Basic P4 %s", name, s->modemVersion,
              s->modemVia, (unsigned long)s->modemId, s->loraMhz, (unsigned long)traffic_tx_count(), NAV_VERSION);
  else
    label_fmt(lblFoot, "Barca %s\nNessun modem: Heltec nella porta USB-A o sui pin GPIO%d/GPIO%d\nNavigate Core Basic P4 %s", name, CONFIG_NAV_MODEM_UART_TX,
              CONFIG_NAV_MODEM_UART_RX, NAV_VERSION);
}

static void refresh_instruments(const nav_state_t* s, int64_t now) {
  bool gpsOn = fresh(s->gpsLastUs, now, 5000000), fix = gpsOn && s->gpsFix;
  bool imuOn = fresh(s->imuLastUs, now, 3000000);
  if(fix) label_fmt(valSog, "%.1f kn", s->sog); else lv_label_set_text(valSog, "--");
  if(fix && s->cog >= 0) label_fmt(valCog, "%03d°", (int)lroundf(s->cog) % 360); else lv_label_set_text(valCog, "--");
  if(imuOn && s->hdgValid) label_fmt(valHdg, "%03d°", (int)lroundf(s->hdg) % 360); else lv_label_set_text(valHdg, "--");
  if(imuOn) {
    label_fmt(valRoll, "%d° %s", (int)lroundf(fabsf(s->roll)), s->roll > 0.5f ? "dr" : (s->roll < -0.5f ? "sx" : ""));
    label_fmt(valRot, "%+d°/min", (int)lroundf(s->rot));
  } else {
    lv_label_set_text(valRoll, "--");
    lv_label_set_text(valRot, "--");
  }
  label_fmt(valLora, "%lu", (unsigned long)s->rxPackets);
  if(s->rxPackets) label_fmt(subLora, "ultimo %d dBm, SNR %.1f", s->lastRssi, s->lastSnr);
  else lv_label_set_text(subLora, s->modemReady ? "in ascolto" : "");
  if(fix) {
    char b[32], c[32];
    fmt_coord(b, sizeof(b), s->lat, true);
    fmt_coord(c, sizeof(c), s->lon, false);
    lv_label_set_text(valLat, b);
    lv_label_set_text(valLon, c);
    label_fmt(subPos, "HDOP %.1f", s->hdop);
  } else {
    lv_label_set_text(valLat, "--");
    lv_label_set_text(valLon, "--");
    lv_label_set_text(subPos, gpsOn ? "in attesa del fix" : "nessun GPS dal modem");
  }
}

static void refresh_boats(int nAll, const nav_state_t* s) {
  // The boats the LoRa / AIS buttons of the radar let through; alarming ones always
  target_t* shown = boatShown;
  nav_settings_t cfg = settings_get();
  int n = 0;
  for(int i = 0; i < nAll; i++) {
    if((tgt[i].alarm && !tgt[i].muted) || (tgt[i].ais ? cfg.showAis : cfg.showLora)) shown[n++] = tgt[i];
  }
  boatShownN = n;
  if(n) lv_obj_add_flag(boatEmpty, LV_OBJ_FLAG_HIDDEN);
  else lv_obj_clear_flag(boatEmpty, LV_OBJ_FLAG_HIDDEN);
  lv_table_set_row_count(boatTable, n + 1);
  for(int i = 0; i < n; i++) {
    const target_t* t = &shown[i];
    char b[80];
    snprintf(b, sizeof(b), "%s%s%s%s%s", t->alarm && !t->muted ? "! " : "", t->ais ? "AIS " : "", t->name, t->stale ? " (vecchio)" : "",
             t->quiet ? " (allarme spento)" : "");
    lv_table_set_cell_value(boatTable, i + 1, 0, b);
    if(s->gpsFix) {
      snprintf(b, sizeof(b), "%.2f", t->distNm); lv_table_set_cell_value(boatTable, i + 1, 1, b);
      snprintf(b, sizeof(b), "%03d°", (int)lround(t->brg) % 360); lv_table_set_cell_value(boatTable, i + 1, 2, b);
    } else {
      lv_table_set_cell_value(boatTable, i + 1, 1, "-");
      lv_table_set_cell_value(boatTable, i + 1, 2, "-");
    }
    snprintf(b, sizeof(b), "%.1f", t->sog); lv_table_set_cell_value(boatTable, i + 1, 3, b);
    if(t->cpaValid) {
      snprintf(b, sizeof(b), "%.2f", t->cpaNm); lv_table_set_cell_value(boatTable, i + 1, 4, b);
      snprintf(b, sizeof(b), "%d:%02d", (int)(t->tcpaS / 60), (int)fmod(t->tcpaS, 60)); lv_table_set_cell_value(boatTable, i + 1, 5, b);
    } else {
      lv_table_set_cell_value(boatTable, i + 1, 4, "-");
      lv_table_set_cell_value(boatTable, i + 1, 5, "-");
    }
  }
}

static void refresh(lv_timer_t* timer) {
  static int tick = 0;
  nav_state_t s = nav_snapshot();
  int64_t now = esp_timer_get_time();
  refresh_status(&s, now);
  if(page == PAGE_INSTR) refresh_instruments(&s, now);
  if(page == PAGE_COMPASS) compass_refresh();
  if(++tick % 4) return;  // the rest once a second
  route_tick();
  refresh_mob(&s, now);
  int n = traffic_copy(tgt, MAX_TARGETS);
  if(n && tgt[0].alarm && !tgt[0].muted) {
    label_fmt(alarmText, "COLLISIONE: %s a %.2f nm tra %d:%02d", tgt[0].name, tgt[0].cpaNm, (int)(tgt[0].tcpaS / 60),
              (int)fmod(tgt[0].tcpaS, 60));
    lv_obj_clear_flag(alarmBar, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_add_flag(alarmBar, LV_OBJ_FLAG_HIDDEN);
  }
  if(page == PAGE_BOATS) refresh_boats(n, &s);
  if(page == PAGE_RADAR) radar_refresh();
  if(page == PAGE_WP) plan_page_refresh(false);
  if(page == PAGE_SETUP && netInfo) {
    net_state_t ns = net_state();
    nav_settings_t cs = settings_get();
    char name[NAV_NAME_LEN];
    settings_boat_name(name);
    if(!cs.wifiSsid[0])
      label_fmt(netInfo, "Rete del nodo: \"Navigate-%s\", password \"navigate\", pagina web http://192.168.4.1\n"
                         "Rete di bordo: nessuna (inserisca il nome qui sopra)", name);
    else
    {
      char why[80] = "in collegamento...";
      if(!ns.connected && ns.lastReason) {
        int r = ns.lastReason;
        const char* t = r == 201 ? "rete non trovata (nome sbagliato o troppo lontana)"
                        : (r == 15 || r == 204 || r == 202 || r == 2 || r == 205 || r == 210 || r == 211) ? "password sbagliata o rifiutata"
                                                                                 : "non riesce";
        snprintf(why, sizeof(why), "%s (codice %d, tentativo %lu)", t, r, (unsigned long)ns.tries);
      }
      static target_t tg[MAX_TARGETS];
      int nt = traffic_copy(tg, MAX_TARGETS), ships = 0;
      for(int i = 0; i < nt; i++) if(tg[i].ais) ships++;
      nav_state_t gs = nav_snapshot();
      char gpsLine[120] = "";
      if(cs.gpsHost[0])
        snprintf(gpsLine, sizeof(gpsLine), "\nGPS %s:%u: %s, %lu righe", cs.gpsHost, cs.gpsPort, ns.gpsUp ? "collegato" : "non collegato",
                 (unsigned long)ns.gpsLines);
      label_fmt(netInfo,
                "Rete del nodo: \"Navigate-%s\", password \"navigate\", http://192.168.4.1\nRete di bordo: %s%s%s%s\n"
                "AIS %s:%u: %s, %lu righe, %lu messaggi AIS, %d navi%s\nUDP %u: %lu righe\nPosizioni GPS valide dalla rete: %lu%s",
                name, !ns.started ? "non avviato (chip C6)" : (ns.connected ? "collegato, indirizzo " : why), ns.connected ? ns.ip : "",
                ns.connected ? "  -  pagina web: http://" : "", ns.connected ? ns.ip : "", cs.aisHost, cs.aisPort,
                ns.tcpUp ? "collegato" : "non collegato", (unsigned long)ns.tcpLines, (unsigned long)ns.aisMsgs, ships, gpsLine, cs.udpPort,
                (unsigned long)ns.udpLines, (unsigned long)ns.netFixes, gs.gpsFix ? "  -  fix: SI" : "  -  fix: no");
    }
  }
  if(page == PAGE_CHAT) refresh_chat(n);
  int unread = chat_unread();
  label_fmt(navChatLabel, unread ? LV_SYMBOL_ENVELOPE "\nChat (%d)" : LV_SYMBOL_ENVELOPE "\nChat", unread);
  lv_obj_set_style_text_color(navChatLabel, lv_color_hex(unread ? C_WARN : C_TEXT), 0);
  if(page == PAGE_CHART) chart_refresh();
}

// ---------- the whole screen ----------

static void build(void) {
  lv_obj_t* scr = lv_screen_active();
  lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
  lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_flex_flow(scr, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_all(scr, 0, 0);
  lv_obj_set_style_pad_row(scr, 0, 0);
  bool land = landscape();

  // Header: name, clock, status strip
  lv_obj_t* head = box(scr);
  lv_obj_set_size(head, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_style_pad_hor(head, 20, 0);
  lv_obj_set_style_pad_ver(head, 8, 0);
  lv_obj_set_flex_flow(head, LV_FLEX_FLOW_ROW_WRAP);
  lv_obj_set_flex_align(head, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
  lv_obj_set_style_pad_row(head, 6, 0);
  lv_obj_set_style_pad_column(head, 10, 0);
  text(head, "Navigate Core Basic", &lv_font_montserrat_28, C_TEXT);
  lblClock = text(head, "--:--:-- UTC", &lv_font_montserrat_20, C_DIM);
  pillLora = make_pill(head);
  pillGps = make_pill(head);
  pillImu = make_pill(head);
  pillSd = make_pill(head);
  if(land) lv_obj_move_to_index(lblClock, -1);  // landscape: everything on one line, the clock at the end
  else lv_obj_add_flag(pillLora, LV_OBJ_FLAG_FLEX_IN_NEW_TRACK);  // portrait: the pills on a second line

  // Pages
  lv_obj_t* body = box(scr);
  lv_obj_set_width(body, LV_PCT(100));
  lv_obj_set_flex_grow(body, 1);
  for(int i = 0; i < PAGES; i++) {
    pages[i] = box(body);
    lv_obj_set_size(pages[i], LV_PCT(100), LV_PCT(100));
  }
  chart_create(pages[PAGE_CHART]);
  build_instruments(pages[PAGE_INSTR]);
  compass_create(pages[PAGE_COMPASS]);
  radar_create(pages[PAGE_RADAR]);
  plan_page_create(pages[PAGE_WP]);
  build_boats(pages[PAGE_BOATS]);
  build_chat(pages[PAGE_CHAT]);
  build_setup(pages[PAGE_SETUP]);


  // Pages other than the chart keep their bottom clear of the floating bar
  for(int i = 0; i < PAGES; i++) if(i != PAGE_CHART) lv_obj_set_style_pad_bottom(pages[i], NAVBAR_H + 24, 0);

  // Navigation bar: floating over the pages, rounded; it goes away after a drag and comes back with a tap
  navBar = lv_obj_create(lv_layer_top());
  lv_obj_set_size(navBar, LV_PCT(96), NAVBAR_H);
  lv_obj_align(navBar, LV_ALIGN_BOTTOM_MID, 0, -12);
  lv_obj_set_style_radius(navBar, 26, 0);
  lv_obj_set_style_bg_color(navBar, lv_color_hex(0x0E1D2C), 0);
  lv_obj_set_style_bg_opa(navBar, LV_OPA_90, 0);
  lv_obj_set_style_border_color(navBar, lv_color_hex(C_LINE), 0);
  lv_obj_set_style_border_width(navBar, 2, 0);
  lv_obj_set_style_shadow_width(navBar, 24, 0);
  lv_obj_set_style_shadow_opa(navBar, LV_OPA_50, 0);
  lv_obj_set_style_pad_all(navBar, 8, 0);
  lv_obj_set_style_pad_column(navBar, 8, 0);
  lv_obj_set_flex_flow(navBar, LV_FLEX_FLOW_ROW);
  lv_obj_clear_flag(navBar, LV_OBJ_FLAG_SCROLLABLE);
  static const char* names[PAGES] = {LV_SYMBOL_IMAGE "\nCarta", LV_SYMBOL_REFRESH "\nRadar", LV_SYMBOL_EYE_OPEN "\nStrumenti", LV_SYMBOL_GPS "\nBussola",
                                     LV_SYMBOL_DIRECTORY "\nWaypoint", LV_SYMBOL_LIST "\nBarche", LV_SYMBOL_ENVELOPE "\nChat", LV_SYMBOL_SETTINGS "\nOpzioni"};
  for(int i = 0; i < PAGES; i++) {
    navBtn[i] = lv_button_create(navBar);
    lv_obj_set_flex_grow(navBtn[i], 1);
    lv_obj_set_height(navBtn[i], LV_PCT(100));
    lv_obj_set_style_radius(navBtn[i], 18, 0);
    lv_obj_set_style_shadow_width(navBtn[i], 0, 0);
    lv_obj_add_event_cb(navBtn[i], nav_click, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    lv_obj_set_style_pad_all(navBtn[i], 2, 0);
    lv_obj_t* l = text(navBtn[i], names[i], &lv_font_montserrat_16, C_TEXT);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(l);
    if(i == PAGE_CHAT) navChatLabel = l;
  }

  build_mob();
  build_alarm();
  show_page(page);
}

// The touch points came half a turn away from the picture (touch top left to press bottom right), in every
// orientation: one half turn here, on the raw points, puts them back.
static lv_indev_read_cb_t touchRead;
// Only a pressed point is new: when the finger lifts, the driver leaves the last point in place, which is
// already turned, and turning it again sent the release (the tap on the chart) to the opposite corner.
static void touch_read(lv_indev_t* indev, lv_indev_data_t* data) {
  static lv_point_t last;
  touchRead(indev, data);
  if(data->state == LV_INDEV_STATE_PRESSED) {
    data->point.x = BSP_LCD_H_RES - 1 - data->point.x;
    data->point.y = BSP_LCD_V_RES - 1 - data->point.y;
    last = data->point;
  } else {
    data->point = last;
  }
}

// The floating bar: a drag (the chart moved, a list scrolled) hides it, a tap brings it back
static void touch_log(lv_event_t* e) {
  static lv_point_t start;
  lv_point_t p;
  lv_indev_get_point(lv_indev_active(), &p);
  if(lv_event_get_code(e) == LV_EVENT_PRESSED) {
    start = p;
    ESP_LOGI(TAG, "touch %d,%d", (int)p.x, (int)p.y);
    return;
  }
  if(!navBar) return;
  // while a keyboard is open (Options, chat, a name to write) the bar stays away
  if(kbPage >= 0 || plan_dialog_open()) { lv_obj_add_flag(navBar, LV_OBJ_FLAG_HIDDEN); return; }
  if(LV_ABS(p.x - start.x) + LV_ABS(p.y - start.y) > 40) lv_obj_add_flag(navBar, LV_OBJ_FLAG_HIDDEN);
  else lv_obj_clear_flag(navBar, LV_OBJ_FLAG_HIDDEN);
}

void ui_start(void) {
  // As bsp_display_start(), with a bigger stack for the LVGL task: decoding the JPEG chart tiles needs it
  bsp_display_cfg_t cfg = {
    .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
    .buffer_size = BSP_LCD_DRAW_BUFF_SIZE,
    .double_buffer = BSP_LCD_DRAW_BUFF_DOUBLE,
    .flags = { .buff_dma = true, .buff_spiram = false, .sw_rotate = true },
  };
  cfg.lvgl_port_cfg.task_stack = 32768;
  disp = bsp_display_start_with_config(&cfg);
  if(!disp) {
    ESP_LOGE(TAG, "screen did not start");
    return;
  }
  nav_settings_t s = settings_get();
  bsp_display_brightness_set(s.brightness);
  lv_indev_t* touch = bsp_display_get_input_dev();
  if(touch) {
    lv_indev_add_event_cb(touch, touch_log, LV_EVENT_PRESSED, NULL);
    lv_indev_add_event_cb(touch, touch_log, LV_EVENT_RELEASED, NULL);
    touchRead = touch->read_cb;
    lv_indev_set_read_cb(touch, touch_read);
  }
  else ESP_LOGW(TAG, "no touch input");
  bsp_display_lock(0);
  apply_rotation();
  build();
  lv_timer_create(refresh, 250, NULL);
  bsp_display_unlock();
  ESP_LOGI(TAG, "screen ready");
}

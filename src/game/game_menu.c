/* game_menu.c - Menue: Haupt, LKW-Konfiguration, Tastenbelegung, Einstellungen */
#include <stdio.h>
#include <string.h>
#include "game/game.h"
#include "core/threadpool.h"

static const char *main_items[] = {"Weiter", "LKW-Konfiguration", "Tastenbelegung", "Einstellungen", "Einstellungen speichern", "Beenden"};
#define N_MAIN 6
#define CFG_HEAD 2          /* Anwenden, Standardwerte */
#define N_SET 12

static int in_pressed(const ts_game *g, SDL_Scancode sc) { return g->plat.pressed[sc]; }

static void set_status(ts_game *g, const char *s) { snprintf(g->status, sizeof g->status, "%s", s); g->status_time = 2.5f; }

static void go_page(ts_game *g, ts_menu_page p) { g->page = p; g->menu_sel = 0; g->menu_scroll = 0; g->rebind_slot = -1; }

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* Auswahl-Navigation mit Scroll. Gibt Delta fuer Links/Rechts (-1,0,1) zurueck (Shift = 10) */
static int nav(ts_game *g, int count, int visible, int *step_mult) {
  if (in_pressed(g, SDL_SCANCODE_DOWN)) g->menu_sel = (g->menu_sel + 1) % count;
  if (in_pressed(g, SDL_SCANCODE_UP)) g->menu_sel = (g->menu_sel + count - 1) % count;
  if (in_pressed(g, SDL_SCANCODE_PAGEDOWN)) g->menu_sel = clampi(g->menu_sel + visible, 0, count - 1);
  if (in_pressed(g, SDL_SCANCODE_PAGEUP)) g->menu_sel = clampi(g->menu_sel - visible, 0, count - 1);
  if (g->menu_sel < g->menu_scroll) g->menu_scroll = g->menu_sel;
  if (g->menu_sel >= g->menu_scroll + visible) g->menu_scroll = g->menu_sel - visible + 1;
  *step_mult = (g->plat.down[SDL_SCANCODE_LSHIFT] || g->plat.down[SDL_SCANCODE_RSHIFT]) ? 10 : 1;
  int d = 0;
  if (in_pressed(g, SDL_SCANCODE_RIGHT)) d = 1;
  if (in_pressed(g, SDL_SCANCODE_LEFT)) d = -1;
  return d;
}

static int is_back(const ts_game *g) { return in_pressed(g, SDL_SCANCODE_ESCAPE) || in_pressed(g, SDL_SCANCODE_BACKSPACE); }
static int is_enter(const ts_game *g) { return in_pressed(g, SDL_SCANCODE_RETURN) || in_pressed(g, SDL_SCANCODE_KP_ENTER); }

static int visible_rows(const ts_game *g) { int v = (g->plat.height - 120) / 16; return v < 6 ? 6 : v; }

void ts_game_menu_update(ts_game *g, float dt) {
  int mult = 1, d;
  switch (g->page) {
    case PAGE_MAIN: {
      nav(g, N_MAIN, N_MAIN, &mult);
      if (in_pressed(g, SDL_SCANCODE_ESCAPE)) { g->page = PAGE_NONE; break; }
      if (is_enter(g)) switch (g->menu_sel) {
        case 0: g->page = PAGE_NONE; break;
        case 1: go_page(g, PAGE_CONFIG); break;
        case 2: go_page(g, PAGE_KEYS); break;
        case 3: go_page(g, PAGE_SETTINGS); break;
        case 4: set_status(g, ts_settings_save(&g->set, g->settings_path) ? "Einstellungen gespeichert" : "Speichern fehlgeschlagen"); g->page = PAGE_NONE; break;
        case 5: g->quit = 1; break;
      }
      break; }
    case PAGE_CONFIG: {
      int count = CFG_HEAD + ts_cfg_field_count;
      d = nav(g, count, visible_rows(g), &mult);
      if (is_back(g)) { ts_game_apply_config(g); set_status(g, "LKW-Konfiguration angewendet"); go_page(g, PAGE_MAIN); break; }
      if (g->menu_sel == 0 && is_enter(g)) { ts_game_apply_config(g); set_status(g, "LKW neu aufgebaut"); g->page = PAGE_NONE; break; }
      if (g->menu_sel == 1 && is_enter(g)) { ts_truck_config_default(&g->set.truck); set_status(g, "Standardwerte"); }
      if (g->menu_sel >= CFG_HEAD && d) {
        const ts_cfg_field *f = &ts_cfg_fields[g->menu_sel - CFG_HEAD];
        float v = ts_cfg_get(&g->set.truck, f) + d * f->step * (f->is_int ? 1 : mult);
        ts_cfg_set(&g->set.truck, f, v);
        ts_truck_config_sanitize(&g->set.truck);
      }
      break; }
    case PAGE_KEYS: {
      int count = ACT_COUNT;
      if (g->rebind_slot >= 0) {
        if (in_pressed(g, SDL_SCANCODE_ESCAPE)) { g->rebind_slot = -1; break; }
        for (int k = 1; k < SDL_NUM_SCANCODES; k++) if (g->plat.pressed[k]) {
          g->set.keys[g->menu_sel][g->rebind_slot] = k;
          g->rebind_slot = -1; break;
        }
        break;
      }
      d = nav(g, count, visible_rows(g), &mult);
      if (d) g->key_slot = clampi(g->key_slot + d, 0, 1);
      int slot = g->key_slot;
      if (is_back(g)) { go_page(g, PAGE_MAIN); break; }
      if (is_enter(g)) g->rebind_slot = slot;
      if (in_pressed(g, SDL_SCANCODE_DELETE)) g->set.keys[g->menu_sel][slot] = 0;
      if (in_pressed(g, SDL_SCANCODE_F12)) { for (int a = 0; a < ACT_COUNT; a++) { g->set.keys[a][0] = ts_actions[a].def[0]; g->set.keys[a][1] = ts_actions[a].def[1]; } }
      break; }
    case PAGE_SETTINGS: {
      d = nav(g, N_SET, N_SET, &mult);
      if (is_back(g)) { go_page(g, PAGE_MAIN); break; }
      if (!d && !is_enter(g)) break;
      if (!d) d = 1;
      switch (g->menu_sel) {
        case 0: {   /* Backend */
          static const char *names[4] = {"software", "software_fast", "opengl", "vulkan"};
          int cur = 0; for (int i = 0; i < 4; i++) if (!strcmp(g->set.backend, names[i])) cur = i;
          for (int tries = 0; tries < 4; tries++) {
            cur = (cur + d + 4) % 4;
            if (ts_render_find_backend(names[cur])) break;
          }
          if (!ts_render_find_backend(names[cur])) { cur = 0; set_status(g, "Kein anderes Backend gebaut"); }
          strncpy(g->set.backend, names[cur], sizeof g->set.backend - 1);
          break; }
        case 1: g->set.win_w = clampi(g->set.win_w + d * 80, 320, 3840); break;
        case 2: g->set.win_h = clampi(g->set.win_h + d * 45, 200, 2160); break;
        case 3: g->rs.color_bits = clampi(g->rs.color_bits + d, 1, 8); g->set.color_bits = g->rs.color_bits; break;
        case 4: g->rs.dither = !g->rs.dither; g->set.dither = g->rs.dither; break;
        case 5: g->rs.tonemap = (g->rs.tonemap + d + 3) % 3; g->set.tonemap = g->rs.tonemap; break;
        case 6: g->rs.auto_exposure = !g->rs.auto_exposure; g->set.auto_exposure = g->rs.auto_exposure; break;
        case 9: g->set.fog = clampi(g->set.fog + d, 0, 3); break;
        case 10: g->set.particles = !g->set.particles; break;
        case 11: g->set.shadows = !g->set.shadows; break;
        case 8: g->set.threads = clampi(g->set.threads + d, 0, 32); g->rs.threads = g->set.threads; break;
        case 7: g->set.ap_speed = fminf(1.6f, fmaxf(0.3f, floorf(g->set.ap_speed * 10.0f + 0.5f) / 10.0f + d * 0.1f)); break;
      }
      break; }
    default: break;
  }
  (void)dt;
}

static void panel(ts_game *g, const char *title, float *x, float *y, float *w) {
  float W = (float)g->plat.width, H = (float)g->plat.height;
  ui_rect(g, 0, 0, W, H, 0, 0, 0, 0.55f);
  *w = W < 700 ? W - 20 : 640; *x = (W - *w) * 0.5f; *y = 20;
  ui_rect(g, *x, *y, *w, H - 40, 0.05f, 0.07f, 0.12f, 0.85f);
  ui_text(g, *x + 16, *y + 10, 2, 1, 0.85f, 0.3f, "%s", title);
}

void ts_game_menu_draw(ts_game *g) {
  float x, y, w;
  float rowh = 16;
  switch (g->page) {
    case PAGE_MAIN:
      panel(g, "TruckSim - Menue", &x, &y, &w);
      for (int i = 0; i < N_MAIN; i++) {
        int sel = i == g->menu_sel;
        if (sel) ui_rect(g, x + 10, y + 50 + i * 26 - 2, w - 20, 22, 0.2f, 0.35f, 0.6f, 0.8f);
        ui_text(g, x + 24, y + 50 + i * 26, 2, sel ? 1 : 0.8f, sel ? 1 : 0.8f, sel ? 1 : 0.8f, "%s", main_items[i]);
      }
      ui_text(g, x + 16, y + 50 + N_MAIN * 26 + 20, 1, 0.7f, 0.7f, 0.7f, "%s", "Pfeile + Enter, ESC = zurueck. Render-Backend-Wechsel wirkt erst nach Neustart.");
      break;
    case PAGE_CONFIG: {
      panel(g, "LKW-Konfiguration", &x, &y, &w);
      int count = CFG_HEAD + ts_cfg_field_count, vis = visible_rows(g);
      ui_text(g, x + 16, y + 34, 1, 0.7f, 0.7f, 0.7f, "%s", "Hoch/Runter waehlen, Links/Rechts aendern (Shift = x10), ESC = anwenden & zurueck");
      for (int i = 0; i < vis && g->menu_scroll + i < count; i++) {
        int idx = g->menu_scroll + i; int sel = idx == g->menu_sel;
        float ry = y + 54 + i * rowh;
        if (sel) ui_rect(g, x + 8, ry - 1, w - 16, rowh, 0.2f, 0.35f, 0.6f, 0.8f);
        if (idx == 0) ui_text(g, x + 16, ry, 1, 0.6f, 1, 0.6f, "%s", "[ Anwenden und LKW neu starten ]");
        else if (idx == 1) ui_text(g, x + 16, ry, 1, 1, 0.7f, 0.5f, "%s", "[ Standardwerte laden ]");
        else {
          const ts_cfg_field *f = &ts_cfg_fields[idx - CFG_HEAD];
          float v = ts_cfg_get(&g->set.truck, f);
          ui_text(g, x + 16, ry, 1, 0.9f, 0.9f, 0.9f, "%s", f->label);
          if (f->is_int) ui_text(g, x + w - 140, ry, 1, 1, 1, 0.5f, "%d", (int)v);
          else ui_text(g, x + w - 140, ry, 1, 1, 1, 0.5f, "%.3g", v);
        }
      }
      ui_text(g, x + 16, y + 56 + vis * rowh, 1, 0.6f, 0.6f, 0.6f, "Gesamtmasse: %.1f t  Leistung/Gewicht: %.1f kW/t", (g->set.truck.chassis_mass + (g->set.truck.has_trailer ? g->set.truck.trailer_mass + g->set.truck.payload_mass : 0)) / 1000.0f,
              g->set.truck.power_kw / ((g->set.truck.chassis_mass + (g->set.truck.has_trailer ? g->set.truck.trailer_mass + g->set.truck.payload_mass : 0)) / 1000.0f));
      break; }
    case PAGE_KEYS: {
      static int slot_dummy = 0; (void)slot_dummy;
      panel(g, "Tastenbelegung", &x, &y, &w);
      int count = ACT_COUNT, vis = visible_rows(g);
      ui_text(g, x + 16, y + 34, 1, 0.7f, 0.7f, 0.7f, "%s", g->rebind_slot >= 0 ? "Taste druecken... (ESC = abbrechen)" : "Links/Rechts Slot, Enter = belegen, Entf = loeschen, F12 = Standard, ESC = zurueck");
      for (int i = 0; i < vis && g->menu_scroll + i < count; i++) {
        int idx = g->menu_scroll + i; int sel = idx == g->menu_sel;
        float ry = y + 54 + i * rowh;
        if (sel) ui_rect(g, x + 8, ry - 1, w - 16, rowh, 0.2f, 0.35f, 0.6f, 0.8f);
        ui_text(g, x + 16, ry, 1, 0.9f, 0.9f, 0.9f, "%s", ts_actions[idx].label);
        for (int s = 0; s < 2; s++) {
          int k = g->set.keys[idx][s];
          const char *nm = k ? SDL_GetScancodeName((SDL_Scancode)k) : "-";
          if (!nm[0]) nm = "?";
          int active = sel && g->rebind_slot == s;
          int cur = sel && g->key_slot == s;
          ui_text(g, x + w - 260 + s * 130, ry, 1, active ? 1 : (cur ? 0.4f : 0.8f), active ? 0.4f : (cur ? 1.0f : 0.8f), active ? 0.4f : (cur ? 0.4f : 0.8f), "%s%s%s", cur ? ">" : "[", active ? "..." : nm, cur ? "<" : "]");
        }
      }
      break; }
    case PAGE_SETTINGS: {
      panel(g, "Einstellungen", &x, &y, &w);
      static const char *tm[3] = {"Clamp", "Reinhard", "ACES"};
      char vals[N_SET][64];
      snprintf(vals[0], 64, "%s", g->set.backend);
      snprintf(vals[1], 64, "%d (Neustart)", g->set.win_w);
      snprintf(vals[2], 64, "%d (Neustart)", g->set.win_h);
      snprintf(vals[3], 64, "%d bit pro Kanal", g->rs.color_bits);
      snprintf(vals[4], 64, "%s", g->rs.dither ? "an" : "aus");
      snprintf(vals[5], 64, "%s", tm[g->rs.tonemap % 3]);
      snprintf(vals[6], 64, "%s", g->rs.auto_exposure ? "an" : "aus");
      { static const char *fogn[4] = {"aus", "leicht", "mittel", "dicht"}; snprintf(vals[9], 64, "%s", fogn[g->set.fog & 3]); }
      snprintf(vals[10], 64, "%s", g->set.particles ? "an" : "aus");
      snprintf(vals[11], 64, "%s", g->set.shadows ? "an" : "aus");
      snprintf(vals[7], 64, "x%.1f", g->set.ap_speed);
      if (g->set.threads) snprintf(vals[8], 64, "%d", g->set.threads); else snprintf(vals[8], 64, "auto (%d)", ts_pool_auto_threads());
      static const char *labels[N_SET] = {"Render-Backend (Neustart)", "Fensterbreite", "Fensterhoehe", "Farbtiefe (simuliert)", "Dithering", "Tonemapping", "Auto-Belichtung", "Autopilot-Tempo (Faktor)", "Rasterizer-Threads (SW)", "Nebel", "Partikel", "Schatten"};
      for (int i = 0; i < N_SET; i++) {
        int sel = i == g->menu_sel;
        float ry = y + 54 + i * 24;
        if (sel) ui_rect(g, x + 8, ry - 2, w - 16, 20, 0.2f, 0.35f, 0.6f, 0.8f);
        ui_text(g, x + 16, ry, 1, 0.9f, 0.9f, 0.9f, "%s", labels[i]);
        ui_text(g, x + w - 250, ry, 1, 1, 1, 0.5f, "%s", vals[i]);
      }
      ui_text(g, x + 16, y + 54 + N_SET * 24 + 16, 1, 0.7f, 0.7f, 0.7f, "%s", "Links/Rechts aendern. Speichern: Hauptmenue -> Einstellungen speichern (auch beim Beenden).");
      break; }
    default: break;
  }
}

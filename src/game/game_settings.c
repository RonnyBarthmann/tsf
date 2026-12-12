#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include "game/game.h"

#define S(x) SDL_SCANCODE_##x
const ts_action_def ts_actions[ACT_COUNT] = {
  [ACT_THROTTLE]   = {"THROTTLE", "Gas", {S(W), S(UP)}},
  [ACT_BRAKE]      = {"BRAKE", "Bremse", {S(S), S(DOWN)}},
  [ACT_STEER_LEFT] = {"STEER_LEFT", "Lenken links", {S(A), S(LEFT)}},
  [ACT_STEER_RIGHT]= {"STEER_RIGHT", "Lenken rechts", {S(D), S(RIGHT)}},
  [ACT_HANDBRAKE]  = {"HANDBRAKE", "Handbremse", {S(SPACE), 0}},
  [ACT_DIFFLOCK]   = {"DIFFLOCK", "Differenzialsperre", {S(X), 0}},
  [ACT_SHIFT_UP]   = {"SHIFT_UP", "Hochschalten (R-N-D)", {S(E), S(PAGEUP)}},
  [ACT_SHIFT_DOWN] = {"SHIFT_DOWN", "Runterschalten", {S(Q), S(PAGEDOWN)}},
  [ACT_CAMERA]     = {"CAMERA", "Kamera wechseln", {S(C), 0}},
  [ACT_WHEEL_NEXT] = {"WHEEL_NEXT", "Radkamera: naechstes Rad", {S(V), 0}},
  [ACT_RESET]      = {"RESET", "LKW zuruecksetzen", {S(R), 0}},
  [ACT_MENU]       = {"MENU", "Menue", {S(ESCAPE), S(TAB)}},
  [ACT_HUD]        = {"HUD", "HUD an/aus", {S(H), 0}},
  [ACT_VIEW_TEXTURED]      = {"VIEW_TEXTURED", "Ansicht: Textur", {S(F1), 0}},
  [ACT_VIEW_ZBUFFER]       = {"VIEW_ZBUFFER", "Ansicht: Z-Buffer", {S(F2), 0}},
  [ACT_VIEW_WIRE]          = {"VIEW_WIRE", "Ansicht: Wireframe", {S(F3), 0}},
  [ACT_VIEW_NORMALS_VIEW]  = {"VIEW_NORMALS_VIEW", "Ansicht: Normalen (View)", {S(F4), 0}},
  [ACT_VIEW_NORMALS_WORLD] = {"VIEW_NORMALS_WORLD", "Ansicht: Normalen (Welt)", {S(F5), 0}},
  [ACT_DITHER]     = {"DITHER", "Dithering an/aus", {S(F6), 0}},
  [ACT_BITS_DOWN]  = {"BITS_DOWN", "Farbtiefe -", {S(LEFTBRACKET), 0}},
  [ACT_BITS_UP]    = {"BITS_UP", "Farbtiefe +", {S(RIGHTBRACKET), 0}},
  [ACT_AUTOEXPOSURE] = {"AUTOEXPOSURE", "Auto-Belichtung an/aus", {S(F7), 0}},
  [ACT_TONEMAP]    = {"TONEMAP", "Tonemapping wechseln", {S(F8), 0}},
  [ACT_EXPOSURE_DOWN] = {"EXPOSURE_DOWN", "Belichtung -", {S(MINUS), 0}},
  [ACT_EXPOSURE_UP]   = {"EXPOSURE_UP", "Belichtung +", {S(EQUALS), 0}},
  [ACT_FREE_FORWARD] = {"FREE_FORWARD", "FreeCam vor", {S(W), 0}},
  [ACT_FREE_BACK]    = {"FREE_BACK", "FreeCam zurueck", {S(S), 0}},
  [ACT_FREE_LEFT]    = {"FREE_LEFT", "FreeCam links", {S(A), 0}},
  [ACT_FREE_RIGHT]   = {"FREE_RIGHT", "FreeCam rechts", {S(D), 0}},
  [ACT_FREE_UP]      = {"FREE_UP", "FreeCam hoch", {S(E), 0}},
  [ACT_FREE_DOWN]    = {"FREE_DOWN", "FreeCam runter", {S(Q), 0}},
  [ACT_AUTOPILOT_TOGGLE] = {"AUTOPILOT_TOGGLE", "Autopilot an/aus", {S(P), 0}},
  [ACT_AUTOPILOT_HOLD]   = {"AUTOPILOT_HOLD", "Autopilot solange gehalten", {S(O), 0}},
  [ACT_AUTOPILOT_STEER]  = {"AUTOPILOT_STEER", "Autopilot nur Lenken (gehalten)", {S(I), 0}},
  [ACT_FREE_FAST]    = {"FREE_FAST", "FreeCam schnell", {S(LSHIFT), 0}},
};
#undef S

/* ---------------- LKW-Konfigurationsfelder ---------------- */
#define FF(k, l, t, m, mn, mx, st) {k, l, t, offsetof(ts_truck_config, m), mn, mx, st}
#define FG(n) FF("gear" #n, "Gang " #n " Uebersetzung", 0, gear_ratio[n - 1], 0.5f, 20.0f, 0.05f)
const ts_cfg_field ts_cfg_fields[] = {
  FF("chassis_mass", "Zugmaschine Masse (kg)", 0, chassis_mass, 3000, 20000, 250),
  FF("cog_height", "Schwerpunkthoehe (m)", 0, cog_height, 0.6f, 1.6f, 0.05f),
  FF("track_width", "Spurweite (m)", 0, track_width, 1.6f, 2.4f, 0.05f),
  FF("axles", "Achsen Zugmaschine (2-3)", 1, axles, 2, 3, 1),
  FF("driven_axles", "Angetriebene Achsen", 1, driven_axles, 1, 2, 1),
  FF("max_steer_deg", "Max. Lenkwinkel (Grad)", 0, max_steer_deg, 15, 55, 1),
  FF("power_kw", "Motorleistung (kW)", 0, power_kw, 80, 700, 10),
  FF("max_rpm", "Max. Drehzahl (U/min)", 0, max_rpm, 1500, 4000, 50),
  FF("idle_rpm", "Leerlaufdrehzahl", 0, idle_rpm, 500, 1000, 25),
  FF("engine_inertia", "Motor-Traegheit (kgm2)", 0, engine_inertia, 0.5f, 8.0f, 0.25f),
  FF("engine_friction", "Motorbremse (Anteil)", 0, engine_friction, 0.05f, 0.6f, 0.01f),
  FF("ngears", "Anzahl Gaenge", 1, ngears, 3, 12, 1),
  FG(1), FG(2), FG(3), FG(4), FG(5), FG(6), FG(7), FG(8), FG(9), FG(10), FG(11), FG(12),
  FF("reverse_ratio", "Rueckwaertsgang", 0, reverse_ratio, 2.0f, 20.0f, 0.5f),
  FF("final_drive", "Achsuebersetzung", 0, final_drive, 2.0f, 6.0f, 0.05f),
  FF("automatic", "Automatikgetriebe (0/1)", 1, automatic, 0, 1, 1),
  FF("clutch_torque_factor", "Kupplung Max-Moment (x)", 0, clutch_torque_factor, 0.8f, 4.0f, 0.1f),
  FF("wheel_radius", "Radradius (m)", 0, wheel_radius, 0.35f, 0.65f, 0.01f),
  FF("wheel_inertia", "Rad-Traegheit (kgm2)", 0, wheel_inertia, 4, 50, 1),
  FF("tire_mu", "Reifen Haftbeiwert", 0, tire_mu, 0.3f, 1.5f, 0.05f),
  FF("tire_kappa_peak", "Reifen Laengsschlupf-Peak", 0, tire_kappa_peak, 0.05f, 0.3f, 0.01f),
  FF("tire_alpha_peak", "Reifen Schraeglauf-Peak", 0, tire_alpha_peak, 0.08f, 0.4f, 0.01f),
  FF("susp_stiffness", "Federung Haerte (x)", 0, susp_stiffness, 0.4f, 3.0f, 0.1f),
  FF("susp_damping_ratio", "Federung Daempfung", 0, susp_damping_ratio, 0.1f, 1.0f, 0.05f),
  FF("arb_stiffness", "Stabilisator (N/m)", 0, arb_stiffness, 0, 600000, 10000),
  FF("brake_torque", "Bremsmoment je Rad (Nm)", 0, brake_torque, 2000, 25000, 500),
  FF("cd_area", "Luftwiderstand cw*A (m2)", 0, cd_area, 1, 12, 0.5f),
  FF("has_trailer", "Auflieger (0/1)", 1, has_trailer, 0, 1, 1),
  FF("trailer_mass", "Auflieger Leermasse (kg)", 0, trailer_mass, 2000, 15000, 250),
  FF("payload_mass", "Ladung (kg)", 0, payload_mass, 0, 35000, 500),
  FF("trailer_axles", "Auflieger Achsen (1-3)", 1, trailer_axles, 1, 3, 1),
  FF("fifth_roll_stiffness", "Sattelkupplung Roll-Steifigkeit", 0, fifth_roll_stiffness, 50000, 2000000, 50000),
};
const int ts_cfg_field_count = (int)(sizeof ts_cfg_fields / sizeof ts_cfg_fields[0]);

float ts_cfg_get(const ts_truck_config *c, const ts_cfg_field *f) {
  const char *p = (const char *)c + f->off;
  return f->is_int ? (float)*(const int *)p : *(const float *)p;
}
void ts_cfg_set(ts_truck_config *c, const ts_cfg_field *f, float v) {
  if (v < f->min) v = f->min;
  if (v > f->max) v = f->max;
  char *p = (char *)c + f->off;
  if (f->is_int) *(int *)p = (int)(v + (v >= 0 ? 0.5f : -0.5f)); else *(float *)p = v;
}

void ts_truck_config_sanitize(ts_truck_config *c) {
  if (c->axles < 2) c->axles = 2;
  if (c->axles > 3) c->axles = 3;
  if (c->driven_axles > c->axles - 1) c->driven_axles = c->axles - 1;
  if (c->driven_axles < 1) c->driven_axles = 1;
  if (c->ngears > 12) c->ngears = 12;
  if (c->ngears < 1) c->ngears = 1;
  if (c->trailer_axles < 1) c->trailer_axles = 1;
  if (c->trailer_axles > 3) c->trailer_axles = 3;
  if (c->idle_rpm > c->max_rpm * 0.5f) c->idle_rpm = c->max_rpm * 0.5f;
}

/* ---------------- Settings ---------------- */

void ts_settings_defaults(ts_settings *s) {
  memset(s, 0, sizeof *s);
  strcpy(s->backend, "software");
  s->win_w = 960; s->win_h = 540;
  for (int a = 0; a < ACT_COUNT; a++) { s->keys[a][0] = ts_actions[a].def[0]; s->keys[a][1] = ts_actions[a].def[1]; }
  ts_truck_config_default(&s->truck);
  s->color_bits = 8; s->dither = 1; s->tonemap = 2; s->auto_exposure = 1;
  s->ap_speed = 1.0f; s->fog = 1; s->particles = 1; s->shadows = 0;
  strcpy(s->map_path, "maps/world.map");
}

int ts_settings_save(const ts_settings *s, const char *path) {
  FILE *f = fopen(path, "w");
  if (!f) return 0;
  fprintf(f, "# TruckSim settings\nbackend %s\nwindow %d %d\nbits %d\ndither %d\ntonemap %d\nautoexposure %d\napspeed %.2f\nthreads %d\nfog %d\nparticles %d\nshadows %d\n",
          s->backend, s->win_w, s->win_h, s->color_bits, s->dither, s->tonemap, s->auto_exposure, s->ap_speed, s->threads, s->fog, s->particles, s->shadows);
  if (s->map_path[0]) fprintf(f, "map %s\n", s->map_path);
  for (int a = 0; a < ACT_COUNT; a++) {
    const char *k0 = s->keys[a][0] ? SDL_GetScancodeName((SDL_Scancode)s->keys[a][0]) : "-";
    const char *k1 = s->keys[a][1] ? SDL_GetScancodeName((SDL_Scancode)s->keys[a][1]) : "-";
    fprintf(f, "bind %s = %s | %s\n", ts_actions[a].name, k0[0] ? k0 : "-", k1[0] ? k1 : "-");
  }
  for (int i = 0; i < ts_cfg_field_count; i++)
    fprintf(f, "truck %s %g\n", ts_cfg_fields[i].key, ts_cfg_get(&s->truck, &ts_cfg_fields[i]));
  fclose(f);
  return 1;
}

static void trim(char *s) {
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' || s[n - 1] == ' ')) s[--n] = 0;
}

int ts_settings_load(ts_settings *s, const char *path) {
  FILE *f = fopen(path, "r");
  if (!f) return 0;
  char line[256];
  while (fgets(line, sizeof line, f)) {
    if (line[0] == '#') continue;
    trim(line);
    char key[32];
    if (sscanf(line, "%31s", key) != 1) continue;
    const char *rest = line + strlen(key);
    while (*rest == ' ') rest++;
    if (!strcmp(key, "backend")) { strncpy(s->backend, rest, sizeof s->backend - 1); }
    else if (!strcmp(key, "window")) sscanf(rest, "%d %d", &s->win_w, &s->win_h);
    else if (!strcmp(key, "bits")) s->color_bits = atoi(rest);
    else if (!strcmp(key, "dither")) s->dither = atoi(rest);
    else if (!strcmp(key, "tonemap")) s->tonemap = atoi(rest);
    else if (!strcmp(key, "autoexposure")) s->auto_exposure = atoi(rest);
    else if (!strcmp(key, "fog")) s->fog = atoi(rest);
    else if (!strcmp(key, "particles")) s->particles = atoi(rest);
    else if (!strcmp(key, "shadows")) s->shadows = atoi(rest);
    else if (!strcmp(key, "threads")) s->threads = atoi(rest);
    else if (!strcmp(key, "apspeed")) { s->ap_speed = (float)atof(rest); if (s->ap_speed < 0.3f) s->ap_speed = 0.3f; if (s->ap_speed > 1.6f) s->ap_speed = 1.6f; }
    else if (!strcmp(key, "map")) strncpy(s->map_path, rest, sizeof s->map_path - 1);
    else if (!strcmp(key, "bind")) {
      char name[40], k0[40] = "-", k1[40] = "-";
      const char *eq = strchr(rest, '=');
      if (!eq) continue;
      size_t nl = (size_t)(eq - rest); if (nl >= sizeof name) continue;
      memcpy(name, rest, nl); name[nl] = 0; trim(name);
      const char *r2 = eq + 1; while (*r2 == ' ') r2++;
      const char *bar = strchr(r2, '|');
      if (bar) {
        size_t l0 = (size_t)(bar - r2); if (l0 >= sizeof k0) l0 = sizeof k0 - 1;
        memcpy(k0, r2, l0); k0[l0] = 0; trim(k0);
        const char *r3 = bar + 1; while (*r3 == ' ') r3++;
        strncpy(k1, r3, sizeof k1 - 1); k1[sizeof k1 - 1] = 0; trim(k1);
      } else { strncpy(k0, r2, sizeof k0 - 1); trim(k0); }
      for (int a = 0; a < ACT_COUNT; a++) if (!strcmp(ts_actions[a].name, name)) {
        s->keys[a][0] = strcmp(k0, "-") ? (int)SDL_GetScancodeFromName(k0) : 0;
        s->keys[a][1] = strcmp(k1, "-") ? (int)SDL_GetScancodeFromName(k1) : 0;
        if (s->keys[a][0] == SDL_SCANCODE_UNKNOWN) s->keys[a][0] = 0;
        if (s->keys[a][1] == SDL_SCANCODE_UNKNOWN) s->keys[a][1] = 0;
      }
    } else if (!strcmp(key, "truck")) {
      char k[40]; float v;
      if (sscanf(rest, "%39s %f", k, &v) == 2)
        for (int i = 0; i < ts_cfg_field_count; i++) if (!strcmp(ts_cfg_fields[i].key, k)) ts_cfg_set(&s->truck, &ts_cfg_fields[i], v);
    }
  }
  fclose(f);
  ts_truck_config_sanitize(&s->truck);
  return 1;
}

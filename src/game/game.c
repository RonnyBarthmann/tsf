/* game.c - Hauptschleife, Fahrzeug-Darstellung, Kameras, HUD */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "game/game.h"
#include "core/util.h"

#define UITEXT_POOL 65536

/* ---------------- Eingabe ---------------- */

int ts_action_down(const ts_game *g, ts_action a) {
  for (int s = 0; s < 2; s++) { int k = g->set.keys[a][s]; if (k && g->plat.down[k]) return 1; }
  return 0;
}
int ts_action_pressed(const ts_game *g, ts_action a) {
  for (int s = 0; s < 2; s++) { int k = g->set.keys[a][s]; if (k && g->plat.pressed[k]) return 1; }
  return 0;
}
const char *ts_cam_name(ts_cam_mode m) {
  static const char *n[CAM_COUNT] = {"Fahrer", "Rad", "Vogelperspektive", "FreeCam"};
  return n[m];
}

/* ---------------- UI-Helfer ---------------- */

void ui_rect(ts_game *g, float x, float y, float w, float h, float r, float gr, float b, float a) {
  ts_ui_cmd c; memset(&c, 0, sizeof c);
  c.type = TS_UI_RECT; c.x = x; c.y = y; c.w = w; c.h = h; c.r = r; c.g = gr; c.b = b; c.a = a;
  TS_ARR_PUSH(g->ui, g->nui, g->capui, c);
}
void ui_text(ts_game *g, float x, float y, int scale, float r, float gr, float b, const char *fmt, ...) {
  if (!g->uitext) { g->uitext_cap = UITEXT_POOL; g->uitext = ts_xmalloc(g->uitext_cap); }
  char tmp[512];
  va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
  size_t n = strlen(tmp) + 1;
  if (g->uitext_len + n > g->uitext_cap) return;
  char *p = g->uitext + g->uitext_len; memcpy(p, tmp, n); g->uitext_len += n;
  ts_ui_cmd c; memset(&c, 0, sizeof c);
  c.type = TS_UI_TEXT; c.x = x; c.y = y; c.r = r; c.g = gr; c.b = b; c.a = 1; c.text = p; c.scale = scale;
  TS_ARR_PUSH(g->ui, g->nui, g->capui, c);
}

/* ---------------- Fahrzeug-Meshes ---------------- */

static void destroy_truck_meshes(ts_game *g) {
  if (!g->meshes_built) return;
  ts_mesh_id ids[] = {g->m_unit_box, g->m_cab, g->m_frame, g->m_trailer, g->m_wheel_single, g->m_wheel_dual, g->m_plate};
  for (size_t i = 0; i < sizeof ids / sizeof ids[0]; i++) g->be->mesh_destroy(g->rd, ids[i]);
  g->meshes_built = 0;
}

static void build_truck_meshes(ts_game *g) {
  destroy_truck_meshes(g);
  const ts_truck_config *c = &g->set.truck;
  ts_meshbuf mb; mb_init(&mb);
  float gnd = -c->cog_height;

  mb_box(&mb, v3(0, 0, 0), v3(0.5f, 0.5f, 0.5f), v3(1, 1, 1), 1.0f);
  g->m_unit_box = mb_upload(&mb, g->be, g->rd); mb_clear(&mb);

  /* Partikel: Billboard-Quad + weiche Puff-Textur (Deckkraft = Rotkanal) */
  {
    vec3 nz = v3(0, 0, 1), w1 = v3(1, 1, 1);
    uint32_t a = mb_vertex(&mb, v3(-0.5f, -0.5f, 0), nz, (vec2){0, 1}, w1), b = mb_vertex(&mb, v3(0.5f, -0.5f, 0), nz, (vec2){1, 1}, w1);
    uint32_t c = mb_vertex(&mb, v3(0.5f, 0.5f, 0), nz, (vec2){1, 0}, w1), d = mb_vertex(&mb, v3(-0.5f, 0.5f, 0), nz, (vec2){0, 0}, w1);
    mb_quad(&mb, a, b, c, d);
    g->m_quad = mb_upload(&mb, g->be, g->rd); mb_clear(&mb);
    enum { PS = 64 };
    static float puff[PS * PS * 3];
    for (int y = 0; y < PS; y++) for (int x = 0; x < PS; x++) {
      float dx = (x + 0.5f) / PS * 2 - 1, dy = (y + 0.5f) / PS * 2 - 1, r2 = dx * dx + dy * dy;
      float f = r2 >= 1 ? 0 : (1 - r2) * (1 - r2);
      float n = 0.8f + 0.2f * sinf(dx * 7.1f + dy * 3.3f) * cosf(dy * 6.3f - dx * 2.1f);
      f *= n;
      float *px = &puff[(y * PS + x) * 3]; px[0] = px[1] = px[2] = f;
    }
    ts_texture_desc td = {PS, PS, puff};
    g->t_puff = g->be->texture_create(g->rd, &td);
  }

  /* Fahrerhaus + Stossfaenger */
  float cab_front = c->front_axle_z + 0.8f, cab_len = 2.3f;
  mb_box(&mb, v3(0, gnd + 1.0f + 1.3f, cab_front - cab_len * 0.5f), v3(1.25f, 1.3f, cab_len * 0.5f), v3(0.04f, 0.16f, 0.5f), 1.0f);
  mb_box(&mb, v3(0, gnd + 0.65f, cab_front + 0.1f), v3(1.25f, 0.25f, 0.15f), v3(0.15f, 0.15f, 0.15f), 1.0f);
  mb_box(&mb, v3(0, gnd + 2.0f, cab_front + 0.02f), v3(1.0f, 0.45f, 0.03f), v3(0.02f, 0.03f, 0.04f), 1.0f);   /* Windschutzscheibe */
  g->m_cab = mb_upload(&mb, g->be, g->rd); mb_clear(&mb);

  /* Rahmen */
  float rear = c->rear_axle_z - (c->axles - 2) * c->axle_spacing - 0.9f, front = c->front_axle_z + 0.7f;
  mb_box(&mb, v3(0, gnd + 0.75f, (rear + front) * 0.5f), v3(0.6f, 0.15f, (front - rear) * 0.5f), v3(0.03f, 0.03f, 0.03f), 1.0f);
  g->m_frame = mb_upload(&mb, g->be, g->rd); mb_clear(&mb);

  /* Sattelplatte */
  mb_box(&mb, v3(0, gnd + c->fifth_wheel_height - 0.06f, c->rear_axle_z + c->fifth_wheel_offset), v3(0.8f, 0.06f, 0.6f), v3(0.04f, 0.04f, 0.04f), 1.0f);
  g->m_plate = mb_upload(&mb, g->be, g->rd); mb_clear(&mb);

  /* Auflieger */
  float tg = -c->trailer_cog_height;
  float len = c->trailer_size.z;
  mb_box(&mb, v3(0, tg + 0.9f + 1.3f, 0), v3(c->trailer_size.x * 0.5f, 1.3f, len * 0.5f), v3(0.55f, 0.55f, 0.58f), 1.0f);
  mb_box(&mb, v3(0, tg + 0.7f, 0), v3(1.0f, 0.2f, len * 0.5f - 0.3f), v3(0.03f, 0.03f, 0.03f), 1.0f);
  g->m_trailer = mb_upload(&mb, g->be, g->rd); mb_clear(&mb);

  /* Raeder */
  float R = c->wheel_radius;
  mb_cylinder_x(&mb, v3(0, 0, 0), R, 0.40f, 20, v3(0.015f, 0.015f, 0.015f));
  mb_cylinder_x(&mb, v3(0, 0, 0), R * 0.55f, 0.43f, 12, v3(0.25f, 0.25f, 0.27f));
  g->m_wheel_single = mb_upload(&mb, g->be, g->rd); mb_clear(&mb);
  mb_cylinder_x(&mb, v3(0, 0, 0), R, 0.80f, 20, v3(0.015f, 0.015f, 0.015f));
  mb_cylinder_x(&mb, v3(0, 0, 0), R * 0.55f, 0.83f, 12, v3(0.25f, 0.25f, 0.27f));
  g->m_wheel_dual = mb_upload(&mb, g->be, g->rd);
  mb_free(&mb);
  g->meshes_built = 1;
}

/* ---------------- Welt / Spawn ---------------- */

static void spawn_npcs(ts_game *g) {
  ts_npc_world_free(&g->npcs); ts_npc_world_init(&g->npcs);
  ts_rng rng; ts_rng_seed(&rng, 1234);
  static const vec3 cols[6] = {{0.6f, 0.05f, 0.05f}, {0.05f, 0.2f, 0.6f}, {0.7f, 0.7f, 0.7f}, {0.1f, 0.4f, 0.1f}, {0.7f, 0.5f, 0.05f}, {0.03f, 0.03f, 0.03f}};
  ts_ground sg; ts_map_query(&g->map, g->map.spawn_pos.x, g->map.spawn_pos.z, &sg);
  for (int r = 0; r < g->map.nroads && g->npcs.n < 40; r++) {
    const ts_road *rd = &g->map.roads[r];
    if (rd->type != ROAD_ASPHALT) continue;
    hermite3 h = ts_road_curve(rd);
    float len = hermite_length(&h, 48);
    int nl = ts_road_lane_count(rd);
    for (int lane = 0; lane < nl; lane++) {
      int count = (int)(len / 70.0f);
      for (int k = 0; k < count; k++) {
        float s = (k + 0.5f) * len / count;
        vec3 p = hermite_eval(&h, s / len);
        if (v3_len(v3_sub(p, g->map.spawn_pos)) < 60.0f) continue;   /* nicht direkt am Spawn */
        float speed = ts_rng_range(&rng, 8.0f, 17.0f);
        int van = ts_rng_float(&rng) < 0.3f;
        vec3 size = van ? v3(2.0f, 2.3f, 5.5f) : v3(1.8f, 1.5f, 4.4f);
        ts_npc_spawn(&g->npcs, &g->map, r, ts_road_lane_reverse(rd, lane) ? lane : lane,
                     ts_road_lane_reverse(rd, lane) ? len - s : s, speed, size, van ? 2500.0f : 1400.0f, cols[(int)(ts_rng_float(&rng) * 5.99f)]);
        if (lane >= rd->lanes_fwd) g->npcs.npcs[g->npcs.n - 1].s = len - s;
      }
    }
  }
}

void ts_game_respawn(ts_game *g) {
  ts_truck_config_sanitize(&g->set.truck);
  ts_vehicle_init(&g->veh, &g->set.truck, &g->map, g->map.spawn_pos.x, g->map.spawn_pos.z, g->map.spawn_yaw);
  spawn_npcs(g);
  g->cb.w = &g->npcs; g->cb.m = &g->map; g->cb.v = &g->veh;
  g->ap_on = 0; g->ap_active = 0;
  ts_particles_clear(&g->ps);
  g->veh.collide_cb = ts_npc_player_callback; g->veh.collide_user = &g->cb;
  if (g->cam_wheel >= g->veh.nwheels) g->cam_wheel = 0;
}

void ts_game_apply_config(ts_game *g) {
  ts_truck_config_sanitize(&g->set.truck);
  build_truck_meshes(g);
  ts_game_respawn(g);
}

/* ---------------- Kamera ---------------- */

typedef struct { vec3 eye, target, up; } cam_t;

static cam_t compute_camera(ts_game *g) {
  cam_t c; c.up = v3(0, 1, 0);
  const ts_vehicle *v = &g->veh; const ts_body *b = &v->body[0];
  const ts_truck_config *cfg = &v->cfg;
  switch (g->cam) {
    case CAM_DRIVER: {
      vec3 eye = ts_body_local_to_world(b, v3(0.55f, -cfg->cog_height + 2.55f, cfg->front_axle_z + 0.35f));
      c.eye = eye; c.target = v3_add(eye, ts_body_forward(b)); c.up = ts_body_up(b);
      break; }
    case CAM_WHEEL: {
      const ts_wheel *w = &v->wheels[g->cam_wheel % v->nwheels];
      const ts_body *wb = &v->body[w->body];
      vec3 rt = ts_body_right(wb);
      vec3 out = w->right ? rt : v3_neg(rt);
      vec3 hub = w->hub;
      c.eye = v3_add(v3_madd(hub, out, 1.6f), v3_add(v3_scale(ts_body_forward(wb), -0.8f), v3(0, 0.5f, 0)));
      c.target = hub;
      break; }
    case CAM_BIRD: {
      float d = g->bird_dist;
      vec3 f = ts_body_forward(b); f.y = 0; f = v3_norm(f);
      vec3 want = v3_add(b->pos, v3_add(v3_scale(f, -d * 0.45f), v3(0, d * 0.9f, 0)));
      g->bird_pos = v3_lerp(g->bird_pos, want, 0.15f);
      c.eye = g->bird_pos; c.target = b->pos;
      break; }
    default: {
      vec3 f = v3(sinf(g->free_yaw) * cosf(g->free_pitch), sinf(g->free_pitch), cosf(g->free_yaw) * cosf(g->free_pitch));
      c.eye = g->free_pos; c.target = v3_add(g->free_pos, f);
      break; }
  }
  return c;
}

/* ---------------- Instanzen ---------------- */

static void push_inst(ts_game *g, ts_mesh_id m, mat4 t, vec3 tint, uint32_t flags) {
  ts_instance in = {m, TS_INVALID, t, tint, TS_INST_VISIBLE | flags, NULL, 0, 0};
  TS_ARR_PUSH(g->inst, g->ninst, g->capinst, in);
}

static void build_instances(ts_game *g) {
  g->ninst = 0;
  for (int i = 0; i < g->mr.ninst; i++) TS_ARR_PUSH(g->inst, g->ninst, g->capinst, g->mr.inst[i]);
  const ts_vehicle *v = &g->veh;
  vec3 w1 = v3(1, 1, 1);
  mat4 tm = ts_body_matrix(&v->body[0]);
  push_inst(g, g->m_frame, tm, w1, 0);
  push_inst(g, g->m_plate, tm, w1, 0);
  if (g->cam != CAM_DRIVER) push_inst(g, g->m_cab, tm, w1, 0);   /* Fahrersicht: Kabine von innen ausblenden */
  if (v->has_trailer) push_inst(g, g->m_trailer, ts_body_matrix(&v->body[1]), w1, 0);
  for (int i = 0; i < v->nwheels; i++) {
    const ts_wheel *w = &v->wheels[i];
    int dual = !w->steered && !(w->body == 0 && w->axle == 0);
    push_inst(g, dual ? g->m_wheel_dual : g->m_wheel_single, ts_vehicle_wheel_matrix(v, i), w1, 0);
  }
  /* NPCs */
  for (int i = 0; i < g->npcs.n; i++) {
    const ts_npc *n = &g->npcs.npcs[i];
    if (!n->active) continue;
    vec3 s = n->size;
    mat4 body = m4_mul(n->matrix, m4_mul(m4_translate(v3(0, -0.2f * s.y, 0)), m4_scale(v3(s.x, 0.6f * s.y, s.z))));
    mat4 cabin = m4_mul(n->matrix, m4_mul(m4_translate(v3(0, 0.25f * s.y, -0.05f * s.z)), m4_scale(v3(0.92f * s.x, 0.5f * s.y, 0.55f * s.z))));
    push_inst(g, g->m_unit_box, body, n->color, 0);
    push_inst(g, g->m_unit_box, cabin, v3_scale(n->color, 0.5f), 0);
  }
  /* Partikel (Blend-Instanzen, hinten -> vorn sortiert) */
  if (g->set.particles) {
    ts_instance tmp[TS_MAX_PARTICLES];
    int n = ts_particles_build(&g->ps, g->cam_pos, g->cam_right, g->cam_up, g->m_quad, g->t_puff, tmp, TS_MAX_PARTICLES);
    for (int i = 0; i < n; i++) TS_ARR_PUSH(g->inst, g->ninst, g->capinst, tmp[i]);
  }
}

/* ---------------- HUD ---------------- */

static void draw_hud(ts_game *g, float fps) {
  const ts_vehicle *v = &g->veh;
  float W = (float)g->plat.width, H = (float)g->plat.height;
  ui_rect(g, 8, 8, 250, 112, 0, 0, 0, 0.45f);
  char gear[16];
  if (v->gear < 0) strcpy(gear, "R"); else if (v->gear == 0) strcpy(gear, "N");
  else snprintf(gear, sizeof gear, "%s%d", v->cfg.automatic ? "D" : "", v->gear);
  ui_text(g, 16, 12, 3, 1, 1, 1, "%3.0f km/h", fabsf(v->speed) * 3.6f);
  ui_text(g, 16, 50, 1, 0.9f, 0.9f, 0.9f, "Gang %-3s %4.0f U/min  Motor %4.0f Nm%s", gear, v->rpm, v->engine_torque, v->locked ? "" : " (Kupplung schleift)");
  float rf = ts_clampf(v->rpm / v->cfg.max_rpm, 0, 1);
  ui_rect(g, 16, 66, 232, 8, 0.2f, 0.2f, 0.2f, 0.8f);
  ui_rect(g, 16, 66, 232 * rf, 8, rf > 0.85f ? 1.0f : 0.2f, rf > 0.85f ? 0.2f : 0.8f, 0.2f, 0.95f);
  ui_rect(g, 16, 78, 110, 6, 0.2f, 0.2f, 0.2f, 0.8f); ui_rect(g, 16, 78, 110 * v->throttle_f, 6, 0.2f, 0.9f, 0.2f, 0.95f);
  ui_rect(g, 138, 78, 110, 6, 0.2f, 0.2f, 0.2f, 0.8f);
  float br = ts_action_down(g, ACT_BRAKE) ? 1.0f : 0.0f;
  ui_rect(g, 138, 78, 110 * br, 6, 0.9f, 0.2f, 0.2f, 0.95f);
  ui_text(g, 16, 88, 1, 0.8f, 0.8f, 0.8f, "Lenkung %+5.1f deg  Sperre: %s  Handbr.: %s", v->steer_angle / TS_DEG2RAD,
          ts_action_down(g, ACT_DIFFLOCK) || g->veh.diff_lock ? "AN" : "aus", ts_action_down(g, ACT_HANDBRAKE) ? "AN" : "aus");
  ui_text(g, 16, 102, 1, 0.8f, 0.8f, 0.8f, "Masse %.1f t  Kamera: %s", ts_vehicle_total_mass(v) / 1000.0f, ts_cam_name(g->cam));

  if (g->ap_active)
    ui_text(g, 16, 124, 2, 0.3f, 1.0f, 0.4f, "AUTOPILOT%s %s  Ziel %.0f km/h", g->ap_steer_only ? " (Lenkung)" : "", g->ap.status, g->ap.v_target * 3.6f);

  /* Raeder: Last (Farbe) / Schlupf */
  float x0 = W - 20.0f - 18.0f * (v->nwheels / 2);
  for (int i = 0; i < v->nwheels; i++) {
    const ts_wheel *w = &v->wheels[i];
    float row = (float)(w->axle >= 10 ? w->axle - 10 + 3 : w->axle);
    float x = x0 + (float)(w->right) * 8.0f + (w->body == 1 ? 0 : 0), y = 12.0f + row * 10.0f;
    (void)x;
    float ld = ts_clampf(w->Fz / 40000.0f, 0, 1);
    float sl = ts_clampf(fabsf(w->slip_ratio) * 3.0f, 0, 1);
    ui_rect(g, W - 60.0f + w->right * 24.0f, y, 20, 8, sl, 0.2f + 0.6f * ld * (1 - sl), 0.2f, w->contact ? 0.9f : 0.25f);
  }
  /* Render-Debug */
  static const char *vm[TS_VIEW_COUNT] = {"Textur", "Z-Buffer", "Wireframe", "Normalen(View)", "Normalen(Welt)"};
  int tin = 0, tdr = 0; float ex = 0;
  g->be->stats(g->rd, &tin, &tdr, &ex);
  ui_text(g, 8, H - 40, 1, 1, 1, 0.6f, "%s | %.0f fps | Ansicht: %s | %d bit%s | Belichtung %.2f%s | Dreiecke %d/%d | NPCs %d | Partikel %d",
          g->be->name, fps, vm[g->rs.view_mode], g->rs.color_bits, g->rs.dither ? "+Dither" : "", ex, g->rs.auto_exposure ? "(auto)" : "(manuell)", tdr, tin, g->npcs.n, g->ps.count);
  ui_text(g, 8, H - 26, 1, 0.85f, 0.85f, 0.85f, "%s", "WASD fahren | E/Q schalten (R-N-D) | Space Handbremse | X Sperre | C Kamera | V Rad | R Reset | ESC Menue | F1-F8 Render-Debug");
  if (g->status_time > 0) ui_text(g, W * 0.5f - 150, 60, 2, 1, 1, 0.4f, "%s", g->status);
}

/* ---------------- Hauptschleife ---------------- */

static void game_update_driving(ts_game *g, float dt) {
  ts_vehicle_input in; memset(&in, 0, sizeof in);
  int free_cam = (g->cam == CAM_FREE);
  float st_target = 0;
  if (!free_cam) {
    in.throttle = ts_action_down(g, ACT_THROTTLE) ? 1.0f : 0.0f;
    in.brake = ts_action_down(g, ACT_BRAKE) ? 1.0f : 0.0f;
    in.handbrake = ts_action_down(g, ACT_HANDBRAKE) ? 1.0f : 0.0f;
    st_target = (ts_action_down(g, ACT_STEER_RIGHT) ? 1.0f : 0.0f) - (ts_action_down(g, ACT_STEER_LEFT) ? 1.0f : 0.0f);
    if (ts_action_pressed(g, ACT_DIFFLOCK)) g->veh.diff_lock = !g->veh.diff_lock;
    in.shift_up = ts_action_pressed(g, ACT_SHIFT_UP);
    in.shift_down = ts_action_pressed(g, ACT_SHIFT_DOWN);
  }
  /* Autopilot: Toggle (P) / Halte-Taste (O) = volle Kontrolle, Halte-Taste (I) = nur Lenkung.
   * Manuelles Bremsen/Lenken schaltet den Toggle-Modus ab. */
  g->ap_steer_only = 0;
  if (!free_cam) {
    int hold = ts_action_down(g, ACT_AUTOPILOT_HOLD);
    int steer_hold = ts_action_down(g, ACT_AUTOPILOT_STEER);
    if (ts_action_pressed(g, ACT_AUTOPILOT_TOGGLE)) g->ap_on = !g->ap_on;
    if (g->ap_on && (in.brake > 0.5f || in.handbrake > 0.5f || fabsf(st_target) > 0.5f)) g->ap_on = 0;
    int full = g->ap_on || hold;
    int act = full || steer_hold;
    if (act && !g->ap_active) ts_ap_engage(&g->ap, &g->map, &g->veh);
    g->ap_active = act;
    if (act) {
      ts_vehicle_input ai;
      g->ap.speed_factor = g->set.ap_speed;
      ts_ap_update(&g->ap, &g->map, &g->veh, dt, &ai, full);
      if (!full) { g->ap_steer_only = 1; ai.throttle = in.throttle; ai.brake = in.brake; ai.handbrake = in.handbrake; ai.shift_up = in.shift_up; ai.shift_down = in.shift_down; }
      in = ai;
      g->steer_in = ai.steer;
      in.diff_lock = g->veh.diff_lock;
      ts_vehicle_update(&g->veh, &in, &g->map, dt);
      return;
    }
  } else g->ap_active = 0;
  float rate = (fabsf(st_target) > 0.01f ? 2.2f : 4.0f) * dt;
  g->steer_in += ts_clampf(st_target - g->steer_in, -rate, rate);
  in.steer = g->steer_in;
  in.diff_lock = g->veh.diff_lock;
  ts_vehicle_update(&g->veh, &in, &g->map, dt);
}

static void game_update_camera_input(ts_game *g, float dt) {
  if (ts_action_pressed(g, ACT_CAMERA)) {
    cam_t c = compute_camera(g);
    ts_cam_mode prev = g->cam;
    g->cam = (ts_cam_mode)((g->cam + 1) % CAM_COUNT);
    if (g->cam == CAM_FREE) {
      g->free_pos = c.eye;
      vec3 f = v3_norm(v3_sub(c.target, c.eye));
      g->free_yaw = atan2f(f.x, f.z); g->free_pitch = asinf(ts_clampf(f.y, -1, 1));
      (void)prev;
    }
    if (g->cam == CAM_BIRD) g->bird_pos = c.eye;
  }
  if (ts_action_pressed(g, ACT_WHEEL_NEXT)) { g->cam_wheel = (g->cam_wheel + 1) % g->veh.nwheels; g->cam = CAM_WHEEL; }
  if (g->cam == CAM_BIRD && g->plat.wheel) g->bird_dist = ts_clampf(g->bird_dist - g->plat.wheel * 4.0f, 10.0f, 150.0f);
  if (g->cam == CAM_FREE) {
    if (g->plat.mouse_down & SDL_BUTTON(SDL_BUTTON_RIGHT)) {
      if (!g->plat.relative_mouse) platform_set_relative_mouse(&g->plat, 1);
      g->free_yaw -= g->plat.mouse_dx * 0.003f;
      g->free_pitch = ts_clampf(g->free_pitch - g->plat.mouse_dy * 0.003f, -1.5f, 1.5f);
    } else if (g->plat.relative_mouse) platform_set_relative_mouse(&g->plat, 0);
    vec3 f = v3(sinf(g->free_yaw) * cosf(g->free_pitch), sinf(g->free_pitch), cosf(g->free_yaw) * cosf(g->free_pitch));
    vec3 r = ts_yaw_right(g->free_yaw);
    float sp = (ts_action_down(g, ACT_FREE_FAST) ? 40.0f : 10.0f) * dt;
    if (ts_action_down(g, ACT_FREE_FORWARD)) g->free_pos = v3_madd(g->free_pos, f, sp);
    if (ts_action_down(g, ACT_FREE_BACK)) g->free_pos = v3_madd(g->free_pos, f, -sp);
    if (ts_action_down(g, ACT_FREE_RIGHT)) g->free_pos = v3_madd(g->free_pos, r, sp);
    if (ts_action_down(g, ACT_FREE_LEFT)) g->free_pos = v3_madd(g->free_pos, r, -sp);
    if (ts_action_down(g, ACT_FREE_UP)) g->free_pos.y += sp;
    if (ts_action_down(g, ACT_FREE_DOWN)) g->free_pos.y -= sp;
  } else if (g->plat.relative_mouse) platform_set_relative_mouse(&g->plat, 0);
}

static void game_render_hotkeys(ts_game *g, float dt) {
  ts_render_settings *rs = &g->rs;
  if (ts_action_pressed(g, ACT_VIEW_TEXTURED)) rs->view_mode = TS_VIEW_TEXTURED;
  if (ts_action_pressed(g, ACT_VIEW_ZBUFFER)) rs->view_mode = TS_VIEW_ZBUFFER;
  if (ts_action_pressed(g, ACT_VIEW_WIRE)) rs->view_mode = TS_VIEW_WIREFRAME;
  if (ts_action_pressed(g, ACT_VIEW_NORMALS_VIEW)) rs->view_mode = TS_VIEW_NORMALS_VIEW;
  if (ts_action_pressed(g, ACT_VIEW_NORMALS_WORLD)) rs->view_mode = TS_VIEW_NORMALS_WORLD;
  if (ts_action_pressed(g, ACT_DITHER)) rs->dither = !rs->dither;
  if (ts_action_pressed(g, ACT_BITS_DOWN) && rs->color_bits > 1) rs->color_bits--;
  if (ts_action_pressed(g, ACT_BITS_UP) && rs->color_bits < 8) rs->color_bits++;
  if (ts_action_pressed(g, ACT_AUTOEXPOSURE)) rs->auto_exposure = !rs->auto_exposure;
  if (ts_action_pressed(g, ACT_TONEMAP)) rs->tonemap = (rs->tonemap + 1) % 3;
  if (ts_action_down(g, ACT_EXPOSURE_DOWN)) rs->exposure *= 1.0f - dt;
  if (ts_action_down(g, ACT_EXPOSURE_UP)) rs->exposure *= 1.0f + dt;
  g->set.color_bits = rs->color_bits; g->set.dither = rs->dither; g->set.tonemap = rs->tonemap; g->set.auto_exposure = rs->auto_exposure;
}

int ts_game_main(int argc, char **argv) {
  ts_game *g = ts_xcalloc(1, sizeof *g);
  ts_ap_init(&g->ap);
  strcpy(g->settings_path, "settings.cfg");
  ts_settings_defaults(&g->set);
  ts_settings_load(&g->set, g->settings_path);
  int max_frames = 0; const char *shot = NULL;
  float cam_opt[5]; int have_cam = 0, opt_cam = -1, opt_view = -1, opt_page = 0, opt_ap = 0;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--backend") && i + 1 < argc) strncpy(g->set.backend, argv[++i], sizeof g->set.backend - 1);
    else if (!strcmp(argv[i], "--frames") && i + 1 < argc) max_frames = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--shot") && i + 1 < argc) shot = argv[++i];
    else if (!strcmp(argv[i], "--threads") && i + 1 < argc) g->set.threads = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--autopilot")) opt_ap = 1;
    else if (!strcmp(argv[i], "--shadows") && i + 1 < argc) g->set.shadows = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--particles") && i + 1 < argc) g->set.particles = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--fog") && i + 1 < argc) g->set.fog = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--demo")) strcpy(g->set.map_path, "demo");
    else if (!strcmp(argv[i], "--map") && i + 1 < argc) strncpy(g->set.map_path, argv[++i], sizeof g->set.map_path - 1);
    else if (!strcmp(argv[i], "--view") && i + 1 < argc) opt_view = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--bits") && i + 1 < argc) g->set.color_bits = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--camera") && i + 1 < argc) opt_cam = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--page") && i + 1 < argc) opt_page = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--cam") && i + 5 < argc) { have_cam = 1; for (int k = 0; k < 5; k++) cam_opt[k] = (float)atof(argv[++i]); }
  }

  g->be = ts_render_find_backend(g->set.backend);
  if (!g->be) { fprintf(stderr, "Backend '%s' nicht verfuegbar -> software\n", g->set.backend); g->be = &ts_backend_software; strcpy(g->set.backend, "software"); }
  if (!platform_init(&g->plat, "TruckSim", g->set.win_w, g->set.win_h, g->be->sdl_window_flags)) return 1;
  g->rd = g->be->create(g->plat.win, g->plat.width, g->plat.height);
  if (!g->rd) { fprintf(stderr, "Renderer-Fehler\n"); return 1; }

  ts_map_init(&g->map);
  if (!strcmp(g->set.map_path, "demo")) ts_map_make_demo(&g->map);                       /* kleine Rundkurs-Demokarte */
  else if (!g->set.map_path[0] || !ts_map_load(&g->map, g->set.map_path)) ts_map_make_world(&g->map);   /* Standard: Weltkarte */
  ts_map_update_cache(&g->map);
  ts_map_render_build(&g->mr, &g->map, g->be, g->rd);

  g->rs = ts_render_default_settings();
  g->rs.color_bits = g->set.color_bits; g->rs.dither = g->set.dither; g->rs.tonemap = g->set.tonemap; g->rs.auto_exposure = g->set.auto_exposure; g->rs.threads = g->set.threads;
  if (opt_view >= 0 && opt_view < TS_VIEW_COUNT) g->rs.view_mode = (ts_view_mode)opt_view;
  g->bird_dist = 40.0f; g->fov = 65.0f; g->show_hud = 1; g->rebind_slot = -1;
  ts_game_apply_config(g);
  if (opt_cam >= 0 && opt_cam < CAM_COUNT) g->cam = (ts_cam_mode)opt_cam;
  if (have_cam) { g->cam = CAM_FREE; g->free_pos = v3(cam_opt[0], cam_opt[1], cam_opt[2]); g->free_yaw = cam_opt[3]; g->free_pitch = cam_opt[4]; }
  else if (g->cam == CAM_FREE) { g->free_pos = v3_add(g->map.spawn_pos, v3(0, 8, -20)); }

  if (opt_ap) g->ap_on = 1;
  if (opt_page > 0) g->page = (ts_menu_page)opt_page;
  double bench_ms = 0; int bench_n = 0;
  double t_prev = platform_time(); int frames = 0; float fps = 60;
  ts_scene sc; memset(&sc, 0, sizeof sc);
  while (!g->plat.quit && !g->quit) {
    platform_poll(&g->plat);
    double now = platform_time();
    float dt = (float)(now - t_prev); t_prev = now;
    if (dt > 0.05f) dt = 0.05f;
    if (dt > 1e-5f) fps = fps * 0.95f + 0.05f / dt;
    g->time_total += dt;
    if (g->status_time > 0) g->status_time -= dt;
    if (g->plat.resized) g->be->resize(g->rd, g->plat.width, g->plat.height);

    g->nui = 0; g->uitext_len = 0;
    if (g->page == PAGE_NONE) {
      if (ts_action_pressed(g, ACT_MENU)) { g->page = PAGE_MAIN; g->menu_sel = 0; if (g->plat.relative_mouse) platform_set_relative_mouse(&g->plat, 0); }
      if (ts_action_pressed(g, ACT_RESET)) ts_game_respawn(g);
      if (ts_action_pressed(g, ACT_HUD)) g->show_hud = !g->show_hud;
      game_render_hotkeys(g, dt);
      game_update_camera_input(g, dt);
      game_update_driving(g, dt);
      if (g->set.particles) ts_particles_update(&g->ps, &g->veh, dt);
    } else {
      ts_game_menu_update(g, dt);
    }

    cam_t cm = compute_camera(g);
    float aspect = (float)g->plat.width / (float)(g->plat.height > 0 ? g->plat.height : 1);
    sc.camera.view = m4_look_at(cm.eye, cm.target, cm.up);
    sc.camera.znear = 0.1f; sc.camera.zfar = 1500.0f;
    sc.camera.proj = m4_perspective((g->cam == CAM_DRIVER ? 70.0f : g->fov) * TS_DEG2RAD, aspect, sc.camera.znear, sc.camera.zfar);
    sc.camera.pos = cm.eye;
    g->cam_pos = cm.eye;
    { vec3 f = v3_norm(v3_sub(cm.target, cm.eye)); g->cam_right = v3_norm(v3_cross(cm.up, f)); g->cam_right = v3_neg(g->cam_right); g->cam_up = v3_cross(g->cam_right, f); }
    sc.light.dir = v3_norm(v3(0.4f, 0.8f, 0.3f));
    sc.light.color = v3(3.0f, 2.8f, 2.4f);
    sc.light.ambient = v3(0.5f, 0.6f, 0.8f);
    sc.light.sky_color = v3(1.5f, 2.2f, 3.5f);
    { static const float fog_d[4] = {0.0f, 0.0015f, 0.004f, 0.012f};
      sc.fog_density = fog_d[g->set.fog < 0 ? 0 : (g->set.fog > 3 ? 3 : g->set.fog)]; sc.fog_color = sc.light.sky_color;
      sc.shadow_center = g->veh.body[0].pos; sc.shadow_radius = 70.0f; g->rs.shadows = g->set.shadows; }
    build_instances(g);
    sc.instances = g->inst; sc.ninstances = g->ninst;
    sc.time = (float)g->time_total; sc.dt = dt;

    if (g->page == PAGE_NONE) { if (g->show_hud) draw_hud(g, fps); }
    else ts_game_menu_draw(g);
    sc.ui = g->ui; sc.nui = g->nui;

    double t_r0 = platform_time();
    g->be->render(g->rd, &sc, &g->rs);
    if (frames >= 5) { bench_ms += (platform_time() - t_r0) * 1000.0; bench_n++; }
    frames++;
    if (max_frames && frames >= max_frames) break;
  }

  if (bench_n) printf("render: %.1f ms/Frame (%d Frames, %dx%d)\n", bench_ms / bench_n, bench_n, g->plat.width, g->plat.height);
  if (shot && g->be->screenshot) g->be->screenshot(g->rd, shot);
  ts_settings_save(&g->set, g->settings_path);
  destroy_truck_meshes(g);
  ts_map_render_free(&g->mr);
  ts_npc_world_free(&g->npcs);
  ts_ap_free(&g->ap);
  ts_map_free(&g->map);
  g->be->destroy(g->rd);
  platform_shutdown(&g->plat);
  free(g->inst); free(g->ui); free(g->uitext);
  free(g);
  return 0;
}

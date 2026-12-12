#include <stdlib.h>
#include <string.h>
#include "physics/npc.h"
#include "core/util.h"

void ts_npc_world_init(ts_npc_world *w) { memset(w, 0, sizeof *w); }
void ts_npc_world_free(ts_npc_world *w) { free(w->npcs); memset(w, 0, sizeof *w); }

static void npc_update_rail_pose(ts_npc *n) {
  float u = ts_clampf(n->s / fmaxf(n->path.length, 1e-3f), 0, 1);
  vec3 p = hermite_eval(&n->path.curve, u);
  vec3 f = v3_norm(hermite_tangent(&n->path.curve, u));
  float yaw = atan2f(f.x, f.z);
  float pitch = -asinf(ts_clampf(f.y, -1, 1));
  n->yaw_rail = yaw;
  n->pos_rail = v3(p.x, p.y + n->size.y * 0.5f + 0.1f, p.z);
  mat4 m = m4_mul(m4_rot_y(yaw), m4_rot_x(pitch));
  M4(m, 0, 3) = n->pos_rail.x; M4(m, 1, 3) = n->pos_rail.y; M4(m, 2, 3) = n->pos_rail.z;
  n->matrix = m;
}

int ts_npc_spawn(ts_npc_world *w, const ts_map *m, int road, int lane, float s0, float speed, vec3 size, float mass, vec3 color) {
  ts_npc n; memset(&n, 0, sizeof n);
  n.active = 1; n.size = size; n.mass = mass; n.color = color;
  n.road = road; n.lane = lane; n.s = s0; n.speed = speed;
  ts_map_track_path(m, road, lane, &n.path);
  npc_update_rail_pose(&n);
  TS_ARR_PUSH(w->npcs, w->n, w->cap, n);
  return w->n - 1;
}

static void npc_activate(ts_npc *n) {
  if (n->physical) return;
  n->physical = 1; n->brake_timer = 0;
  ts_body_init_box(&n->body, n->mass, n->size, n->pos_rail, n->yaw_rail);
  /* Orientierung aus Schienenpose (inkl. Nick) */
  mat3 R;
  for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) R.m[r * 3 + c] = M4(n->matrix, r, c);
  /* Quaternion aus Matrix: ueber Spalten-Achsen ableiten */
  float tr = R.m[0] + R.m[4] + R.m[8];
  quat q;
  if (tr > 0) { float s = sqrtf(tr + 1) * 2; q.w = 0.25f * s; q.x = (R.m[7] - R.m[5]) / s; q.y = (R.m[2] - R.m[6]) / s; q.z = (R.m[3] - R.m[1]) / s; }
  else { q = q_axis_angle(v3(0, 1, 0), n->yaw_rail); }
  n->body.q = q_norm(q);
  ts_body_update_derived(&n->body);
  vec3 f = ts_body_forward(&n->body);
  n->body.vel = v3_scale(f, n->speed);
}

/* einfache Physik: 4 Eckkontakte mit Feder/Daempfer und Reibung */
static void npc_physics(ts_npc *n, ts_map *m, float dt) {
  ts_body *b = &n->body;
  n->brake_timer += dt;
  float hx = n->size.x * 0.5f, hz = n->size.z * 0.4f, hy = n->size.y * 0.5f;
  float k = n->mass * 9.81f / (4 * 0.12f);
  float c = 0.4f * 2 * sqrtf(k * n->mass / 4);
  float brake = n->brake_timer > 0.8f ? 0.5f : 0.0f;
  for (int i = 0; i < 4; i++) {
    vec3 lp = v3((i & 1) ? hx : -hx, -hy + 0.25f, (i & 2) ? hz : -hz);
    vec3 p = ts_body_local_to_world(b, lp);
    ts_ground g; ts_map_query(m, p.x, p.z, &g);
    float pen = g.y - (p.y - 0.25f);
    if (pen <= 0) continue;
    vec3 v = ts_body_point_vel(b, p);
    float vn = v3_dot(v, g.normal);
    float N = fmaxf(0.0f, k * pen - c * vn);
    ts_body_apply_force(b, v3_scale(g.normal, N), p);
    /* Reibung: quer stark, laengs rollend bzw. bremsend */
    vec3 f0 = ts_body_forward(b);
    vec3 fp = v3_norm(v3_sub(f0, v3_scale(g.normal, v3_dot(f0, g.normal))));
    vec3 rp = v3_cross(fp, g.normal);
    float vl = v3_dot(v, fp), vr = v3_dot(v, rp);
    float mu = 0.8f * ts_surface_grip(g.surface);
    float fl = -ts_clampf(vl / 1.0f, -1, 1) * N * (brake * mu + 0.02f);
    float fr = -ts_clampf(vr / 0.5f, -1, 1) * N * mu;
    ts_body_apply_force(b, v3_add(v3_scale(fp, fl), v3_scale(rp, fr)), p);
  }
  ts_body_integrate_velocity(b, dt, v3(0, -9.81f, 0));
}

static void npc_collide_player(ts_npc *n, ts_vehicle *v) {
  ts_obb nb = ts_obb_from_body(&n->body, v3_scale(n->size, 0.5f), v3_zero());
  if (!n->physical) {
    /* Schienen-Pose als OBB */
    mat3 R; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) R.m[r * 3 + c] = M4(n->matrix, r, c);
    nb.c = n->pos_rail; nb.R = R; nb.half = v3_scale(n->size, 0.5f);
  }
  for (int bi = 0; bi < 1 + v->has_trailer; bi++) {
    ts_body *pb = &v->body[bi];
    vec3 half = bi == 0 ? v3_scale(v->cfg.chassis_size, 0.5f) : v3_scale(v->cfg.trailer_size, 0.5f);
    float cy = bi == 0 ? v->cfg.chassis_size.y * 0.5f - v->cfg.cog_height : v->cfg.trailer_size.y * 0.5f - v->cfg.trailer_cog_height;
    ts_obb pbx = ts_obb_from_body(pb, half, v3(0, cy, 0));
    ts_contact ct;
    if (!ts_obb_test(&pbx, &nb, &ct)) continue;
    if (!n->physical) npc_activate(n);
    ts_resolve_contact(pb, &n->body, &ct, 0.1f, 0.4f);
  }
}

void ts_npc_world_step(ts_npc_world *w, ts_map *m, ts_vehicle *player, float dt) {
  for (int i = 0; i < w->n; i++) {
    ts_npc *n = &w->npcs[i];
    if (!n->active) continue;
    if (!n->physical) {
      n->s += n->speed * dt;
      if (n->s >= n->path.length) {
        int r, l;
        if (ts_map_next_track(m, n->road, n->lane, &r, &l)) {
          n->s -= n->path.length; n->road = r; n->lane = l;
          float sp = n->speed;
          ts_map_track_path(m, r, l, &n->path); n->speed = sp;
        } else { n->active = 0; continue; }
      }
      npc_update_rail_pose(n);
    } else {
      npc_physics(n, m, dt);
    }
    /* Distanz-Vorfilter */
    if (player) {
      vec3 pos = n->physical ? n->body.pos : n->pos_rail;
      if (v3_len2(v3_sub(pos, player->body[0].pos)) < 40.0f * 40.0f) npc_collide_player(n, player);
    }
  }
  /* Kollision zwischen NPCs (nur wenn mindestens einer physikalisch) */
  for (int i = 0; i < w->n; i++) for (int j = i + 1; j < w->n; j++) {
    ts_npc *a = &w->npcs[i], *b = &w->npcs[j];
    if (!a->active || !b->active || (!a->physical && !b->physical)) continue;
    vec3 pa = a->physical ? a->body.pos : a->pos_rail, pb = b->physical ? b->body.pos : b->pos_rail;
    if (v3_len2(v3_sub(pa, pb)) > 100.0f) continue;
    ts_obb oa, ob;
    if (a->physical) oa = ts_obb_from_body(&a->body, v3_scale(a->size, 0.5f), v3_zero());
    else { oa.c = a->pos_rail; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) oa.R.m[r * 3 + c] = M4(a->matrix, r, c); oa.half = v3_scale(a->size, 0.5f); }
    if (b->physical) ob = ts_obb_from_body(&b->body, v3_scale(b->size, 0.5f), v3_zero());
    else { ob.c = b->pos_rail; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) ob.R.m[r * 3 + c] = M4(b->matrix, r, c); ob.half = v3_scale(b->size, 0.5f); }
    ts_contact ct;
    if (!ts_obb_test(&oa, &ob, &ct)) continue;
    if (!a->physical) npc_activate(a);
    if (!b->physical) npc_activate(b);
    ts_resolve_contact(&a->body, &b->body, &ct, 0.1f, 0.4f);
  }
  /* Positionsintegration der physikalischen NPCs + Darstellungsmatrix */
  for (int i = 0; i < w->n; i++) {
    ts_npc *n = &w->npcs[i];
    if (!n->active || !n->physical) continue;
    ts_body_integrate_position(&n->body, dt);
    n->matrix = ts_body_matrix(&n->body);
  }
}

void ts_npc_player_callback(void *user, float dt) {
  ts_npc_cb_data *d = (ts_npc_cb_data *)user;
  ts_npc_world_step(d->w, d->m, d->v, dt);
  /* Haeuser: statische Boxen gegen Fahrzeugboxen */
  for (int hi = 0; hi < d->m->nbuildings; hi++) {
    const ts_building *b = &d->m->buildings[hi];
    for (int bi = 0; bi < 1 + d->v->has_trailer; bi++) {
      ts_body *pb = &d->v->body[bi];
      float dx = b->pos.x - pb->pos.x, dz = b->pos.z - pb->pos.z;
      if (dx * dx + dz * dz > 40.0f * 40.0f) continue;
      float s = sinf(b->yaw), c = cosf(b->yaw);
      ts_obb hb; memset(&hb, 0, sizeof hb);
      hb.c = v3(b->pos.x, b->pos.y + b->h * 0.5f, b->pos.z);
      hb.R.m[0] = c; hb.R.m[2] = s; hb.R.m[4] = 1; hb.R.m[6] = -s; hb.R.m[8] = c;
      hb.half = v3(b->w * 0.5f, b->h * 0.5f, b->d * 0.5f);
      vec3 half = bi == 0 ? v3_scale(d->v->cfg.chassis_size, 0.5f) : v3_scale(d->v->cfg.trailer_size, 0.5f);
      ts_obb box = ts_obb_from_body(pb, half, v3_zero());
      ts_contact ct;
      if (ts_obb_test(&hb, &box, &ct)) ts_resolve_contact(pb, NULL, &(ts_contact){v3_neg(ct.normal), ct.depth, ct.point}, 0.05f, 0.4f);
    }
  }
  /* Baeume (explizite): Kreis gegen Fahrzeugboxen */
  for (int ti = 0; ti < d->m->ntrees; ti++) {
    const ts_tree *t = &d->m->trees[ti];
    for (int bi = 0; bi < 1 + d->v->has_trailer; bi++) {
      ts_body *pb = &d->v->body[bi];
      if (v3_len2(v3_sub(t->pos, pb->pos)) > 20.0f * 20.0f) continue;
      vec3 half = bi == 0 ? v3_scale(d->v->cfg.chassis_size, 0.5f) : v3_scale(d->v->cfg.trailer_size, 0.5f);
      ts_obb box = ts_obb_from_body(pb, half, v3_zero());
      ts_contact ct;
      if (ts_circle_obb_test(t->pos, 0.25f * (t->scale > 0.1f ? t->scale : 1.0f), &box, &ct)) {
        /* Baum = statisch: Kontakt aus Sicht des Baums (A=statisch) -> Normale zur Box; B=Fahrzeug */
        ts_resolve_contact(pb, NULL, &(ts_contact){v3_neg(ct.normal), ct.depth, ct.point}, 0.05f, 0.3f);
      }
    }
  }
}

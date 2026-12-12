#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "game/autopilot.h"
#include "core/util.h"

#define PT_STEP 3.0f
#define MAX_PTS 90

typedef struct { vec3 p; float h, s, vmax; } ap_pt;

void ts_ap_init(ts_autopilot *ap) { memset(ap, 0, sizeof *ap); ap->rng = 12345u; ap->speed_factor = 1.0f; ap->status = "aus"; }
void ts_ap_free(ts_autopilot *ap) { free(ap->base); free(ap->alive); free(ap->succ); free(ap->nsucc); ts_ap_init(ap); }

static float rnd(ts_autopilot *ap) { ap->rng = ap->rng * 1664525u + 1013904223u; return (float)(ap->rng >> 8) / 16777216.0f; }
static float wrap_pi(float a) { while (a > TS_PI) a -= 2 * TS_PI; while (a < -TS_PI) a += 2 * TS_PI; return a; }
static int node_of(const ts_autopilot *ap, int road, int lane) { return ap->base[road] + lane; }

/* Geschwindigkeitsbegrenzung je Strassentyp (m/s) */
static float road_vmax(const ts_road *r) {
  if (r->type != ROAD_ASPHALT) return 8.0f;
  if (r->lanes_back == 0 && r->lanes_fwd >= 2) return 24.0f;          /* Autobahn */
  if (r->lanes_back == 0) return 12.5f;                                /* Rampe/Zufahrt */
  return 11.0f;                                                        /* Stadtstrasse */
}

/* ---------------- Graph ---------------- */
static void build_graph(ts_autopilot *ap, const ts_map *m) {
  free(ap->base); free(ap->alive); free(ap->succ); free(ap->nsucc);
  ap->nroads = m->nroads;
  ap->base = ts_xmalloc((size_t)(m->nroads + 1) * sizeof(int));
  int n = 0;
  for (int i = 0; i < m->nroads; i++) { ap->base[i] = n; n += ts_road_lane_count(&m->roads[i]); }
  ap->base[m->nroads] = n; ap->nnodes = n;
  ap->alive = ts_xmalloc((size_t)n + 1); memset(ap->alive, 1, (size_t)n + 1);
  ap->succ = ts_xmalloc((size_t)(n + 1) * AP_MAX_SUCC * sizeof(int));
  ap->nsucc = ts_xcalloc((size_t)n + 1, sizeof(int));
  for (int i = 0; i < m->nroads; i++) {
    int nl = ts_road_lane_count(&m->roads[i]);
    for (int l = 0; l < nl; l++) {
      int cr[AP_MAX_SUCC], cl[AP_MAX_SUCC];
      int nc = ts_map_next_tracks(m, i, l, cr, cl, AP_MAX_SUCC);
      int id = node_of(ap, i, l);
      for (int k = 0; k < nc; k++) ap->succ[id * AP_MAX_SUCC + k] = node_of(ap, cr[k], cl[k]);
      ap->nsucc[id] = nc;
    }
  }
  /* Sackgassen entfernen: Knoten ohne lebendigen Nachfolger sterben, bis nichts mehr aendert */
  int changed = 1;
  while (changed) {
    changed = 0;
    for (int id = 0; id < n; id++) {
      if (!ap->alive[id]) continue;
      int ok = 0;
      for (int k = 0; k < ap->nsucc[id]; k++) if (ap->alive[ap->succ[id * AP_MAX_SUCC + k]]) { ok = 1; break; }
      if (!ok) { ap->alive[id] = 0; changed = 1; }
    }
  }
  ap->built = 1;
}

/* ---------------- Spur-Geometrie ---------------- */
static void track(const ts_map *m, int road, int lane, ts_path_anim *p) { ts_map_track_path(m, road, lane, p); }
static vec3 tpos(const ts_path_anim *p, float t) { return hermite_eval(&p->curve, t); }
static float tyaw(const ts_path_anim *p, float t) { vec3 d = hermite_tangent(&p->curve, t); return atan2f(d.x, d.z); }

static vec3 veh_fwd(const ts_vehicle *v) { vec3 f = ts_body_forward(&v->body[0]); f.y = 0; return v3_norm(f); }

/* Spur unter dem Fahrzeug finden (bevorzugt Spuren ohne Sackgasse) */
static int acquire(ts_autopilot *ap, const ts_map *m, const ts_vehicle *v) {
  vec3 pos = v->body[0].pos, fwd = veh_fwd(v);
  float best = 1e9f; int br = -1, bl = -1; float bt = 0;
  for (int i = 0; i < m->nroads; i++) {
    const ts_road *r = &m->roads[i];
    float chord = v3_len(v3_sub(r->p1, r->p0));
    vec3 mid = v3_scale(v3_add(r->p0, r->p1), 0.5f);
    if (hypotf(mid.x - pos.x, mid.z - pos.z) > chord * 0.6f + 30.0f) continue;
    int nl = ts_road_lane_count(r);
    for (int l = 0; l < nl; l++) {
      ts_path_anim p; track(m, i, l, &p);
      for (int k = 0; k <= 16; k++) {
        float t = k / 16.0f; vec3 q = tpos(&p, t);
        float d = hypotf(q.x - pos.x, q.z - pos.z);
        if (d > 25.0f) continue;
        float yw = tyaw(&p, t);
        float dot = sinf(yw) * fwd.x + cosf(yw) * fwd.z;
        if (dot < 0.3f) continue;
        float score = d + (ap->alive[node_of(ap, i, l)] ? 0.0f : 40.0f) + 6.0f * (1.0f - dot);
        if (score < best) { best = score; br = i; bl = l; bt = t; }
      }
    }
  }
  if (br < 0) return 0;
  ap->plan_road[0] = br; ap->plan_lane[0] = bl; ap->nplan = 1; ap->t0 = bt;
  ap->has_route = 1; ap->lost_time = 0;
  return 1;
}

void ts_ap_engage(ts_autopilot *ap, const ts_map *m, const ts_vehicle *v) {
  build_graph(ap, m);
  ap->has_route = 0; ap->nplan = 0;
  ap->throttle = ap->brake = 0; ap->steer = v->steer_angle != 0 ? 0 : 0;
  acquire(ap, m, v);
  ap->status = ap->has_route ? "folgt Strecke" : "keine Strasse in der Naehe";
}

/* Plan um weitere Segmente verlaengern (nur ueber Nachfolger ohne Sackgasse) */
static void extend_plan(ts_autopilot *ap, const ts_map *m) {
  while (ap->nplan < AP_MAX_PLAN) {
    int r = ap->plan_road[ap->nplan - 1], l = ap->plan_lane[ap->nplan - 1];
    int cr[AP_MAX_SUCC], cl[AP_MAX_SUCC];
    int nc = ts_map_next_tracks(m, r, l, cr, cl, AP_MAX_SUCC);
    if (nc == 0) return;
    ts_path_anim pa; track(m, r, l, &pa);
    float ey = tyaw(&pa, 1.0f);
    float w[AP_MAX_SUCC], tot = 0; int any_alive = 0;
    for (int k = 0; k < nc; k++) any_alive |= ap->alive[node_of(ap, cr[k], cl[k])];
    for (int k = 0; k < nc; k++) {
      int alive = ap->alive[node_of(ap, cr[k], cl[k])];
      if (any_alive && !alive) { w[k] = 0; continue; }
      ts_path_anim pb; track(m, cr[k], cl[k], &pb);
      float turn = fabsf(wrap_pi(tyaw(&pb, 0.0f) - ey));
      w[k] = turn < 0.4f ? 3.0f : 1.0f;                 /* geradeaus bevorzugt, Abbiegen moeglich */
      tot += w[k];
    }
    if (tot <= 0) return;
    float x = rnd(ap) * tot; int pick = 0;
    for (int k = 0; k < nc; k++) { if (w[k] <= 0) continue; pick = k; if (x < w[k]) break; x -= w[k]; }
    ap->plan_road[ap->nplan] = cr[pick]; ap->plan_lane[ap->nplan] = cl[pick]; ap->nplan++;
  }
}

/* Position auf plan[0] verfolgen; bei Segmentende zum naechsten Segment wechseln */
static int localize(ts_autopilot *ap, const ts_map *m, const ts_vehicle *v) {
  vec3 pos = v->body[0].pos;
  for (int guard = 0; guard < 3; guard++) {
    ts_path_anim p; track(m, ap->plan_road[0], ap->plan_lane[0], &p);
    float lo = fmaxf(0.0f, ap->t0 - 0.05f), hi = fminf(1.0f, ap->t0 + 0.35f);
    float bd = 1e9f, bt = ap->t0;
    for (int k = 0; k <= 28; k++) {
      float t = lo + (hi - lo) * k / 28.0f; vec3 q = tpos(&p, t);
      float d = hypotf(q.x - pos.x, q.z - pos.z);
      if (d < bd) { bd = d; bt = t; }
    }
    ap->t0 = bt; ap->lat_err = bd;
    if (bt > 0.97f && ap->nplan > 1) {      /* naechstes Segment */
      memmove(ap->plan_road, ap->plan_road + 1, (size_t)(ap->nplan - 1) * sizeof(int));
      memmove(ap->plan_lane, ap->plan_lane + 1, (size_t)(ap->nplan - 1) * sizeof(int));
      ap->nplan--; ap->t0 = 0; continue;
    }
    return bd < 22.0f;
  }
  return 1;
}

/* Punkte entlang der Route (alle PT_STEP m) mit Richtung, Abstand und Tempolimit */
static int build_points(ts_autopilot *ap, const ts_map *m, ap_pt *pts, int *route_ends) {
  int n = 0; float s_acc = 0; vec3 prev = v3_zero(); int have_prev = 0;
  *route_ends = 0;
  for (int i = 0; i < ap->nplan && n < MAX_PTS; i++) {
    ts_path_anim p; track(m, ap->plan_road[i], ap->plan_lane[i], &p);
    float vmax = road_vmax(&m->roads[ap->plan_road[i]]);
    float s0 = i == 0 ? ap->t0 * p.length : 0.0f;
    for (float s = s0; s <= p.length && n < MAX_PTS; s += PT_STEP) {
      float t = ts_clampf(s / p.length, 0, 1);
      vec3 q = tpos(&p, t);
      if (have_prev) s_acc += hypotf(q.x - prev.x, q.z - prev.z);
      pts[n].p = q; pts[n].h = tyaw(&p, t); pts[n].s = s_acc; pts[n].vmax = vmax; n++;
      prev = q; have_prev = 1;
    }
  }
  if (n > 0 && n < MAX_PTS) *route_ends = 1;   /* Plan endet vor dem Punktelimit: keine Fortsetzung */
  return n;
}

void ts_ap_update(ts_autopilot *ap, const ts_map *m, const ts_vehicle *v, float dt, ts_vehicle_input *in, int pedals) {
  memset(in, 0, sizeof *in);
  if (!ap->built || ap->nroads != m->nroads) build_graph(ap, m);
  const float speed = v->speed;

  /* Gang einlegen (Automatik: N -> D) */
  if (pedals && v->drive_mode != 1 && fabsf(speed) < 1.0f) {
    static int tick; tick++;
    in->shift_up = (tick % 20) == 0;
  }
  in->diff_lock = v->diff_lock;

  if (!ap->has_route || ap->lost_time > 1.0f) {
    if (!acquire(ap, m, v)) { ap->status = "keine Strasse in der Naehe"; ap->throttle = 0; ap->brake = 0.6f; if (pedals) in->brake = ap->brake; return; }
  }
  if (!localize(ap, m, v)) { ap->lost_time += dt; } else ap->lost_time = 0;
  extend_plan(ap, m);

  ap_pt pts[MAX_PTS]; int route_ends = 0;
  int n = build_points(ap, m, pts, &route_ends);
  if (n < 2) { if (pedals) { in->brake = 1.0f; in->handbrake = 1.0f; } ap->status = "Sackgasse"; return; }

  /* ---- Tempoprofil: Kurven (Querbeschleunigung) und Bremsrampe rueckwaerts ---- */
  float vlim[MAX_PTS];
  const float a_lat = 1.3f, a_brake = 1.0f * fmaxf(ap->speed_factor, 1.0f);
  for (int i = 0; i < n; i++) {
    int a = i - 3 < 0 ? 0 : i - 3, b = i + 3 >= n ? n - 1 : i + 3;
    float ds = pts[b].s - pts[a].s;
    float kappa = ds > 1.0f ? fabsf(wrap_pi(pts[b].h - pts[a].h)) / ds : 0.0f;
    float vc = kappa > 1e-4f ? sqrtf(a_lat / kappa) : 99.0f;
    vlim[i] = fminf(pts[i].vmax, fmaxf(vc, 3.5f)) * ap->speed_factor;
  }
  ap->dist_end = pts[n - 1].s - pts[0].s;
  if (route_ends && !ap->alive[node_of(ap, ap->plan_road[ap->nplan - 1], ap->plan_lane[ap->nplan - 1])]) vlim[n - 1] = 0.0f;  /* Sackgasse voraus */
  for (int i = n - 2; i >= 0; i--) {
    float ds = pts[i + 1].s - pts[i].s;
    float vb = sqrtf(vlim[i + 1] * vlim[i + 1] + 2.0f * a_brake * ds);
    if (vb < vlim[i]) vlim[i] = vb;
  }
  float vt = vlim[0] < vlim[1] ? vlim[0] : vlim[1];
  ap->v_target = vt;
  ap->status = vt < 0.5f ? "Sackgasse voraus" : "folgt Strecke";

  /* ---- Laengsregelung ---- */
  float e = vt - speed, thr = 0, brk = 0;
  if (pedals) {
  if (vt < 0.3f) { brk = speed > 0.5f ? 0.6f : 1.0f; if (speed < 0.5f) in->handbrake = 1.0f; }
  else if (e > 0.3f) thr = ts_clampf(0.12f + 0.3f * e, 0.0f, 1.0f);
  else if (e < -0.6f) brk = ts_clampf(-e * 0.25f, 0.0f, 0.65f);
  float rt = 1.2f * dt, rb = 2.0f * dt;
  ap->throttle += ts_clampf(thr - ap->throttle, -4.0f * dt, rt);
  ap->brake += ts_clampf(brk - ap->brake, -rb * 2, rb);
  in->throttle = ap->throttle; in->brake = ap->brake;
  } else { ap->throttle = ap->brake = 0; }

  /* ---- Querregelung: Pure Pursuit an der Hinterachse ---- */
  vec3 fwd = veh_fwd(v);
  vec3 right = v3(-fwd.z, 0, fwd.x);        /* fwd x up */
  right = v3(-fwd.z * -1.0f, 0, 0);          /* (wird unten sauber gesetzt) */
  right = v3(-cosf(atan2f(fwd.x, fwd.z)), 0, sinf(atan2f(fwd.x, fwd.z)));
  vec3 ref = v3_add(v->body[0].pos, v3_scale(fwd, v->cfg.rear_axle_z));
  float Ld = ts_clampf(5.0f + 0.9f * fabsf(speed), 7.0f, 40.0f);
  int ti = n - 1;
  for (int i = 0; i < n; i++) if (pts[i].s - pts[0].s >= Ld) { ti = i; break; }
  vec3 tp = pts[ti].p;
  float dx = tp.x - ref.x, dz = tp.z - ref.z;
  float xr = dx * right.x + dz * right.z, zf = dx * fwd.x + dz * fwd.z;
  float d2 = dx * dx + dz * dz;
  float kappa = d2 > 1.0f ? 2.0f * xr / d2 : 0.0f;                 /* + = rechts */
  if (zf < 0.0f) kappa = xr >= 0 ? 0.3f : -0.3f;                   /* Ziel hinter uns: voll einschlagen */
  float delta_left = atanf(v->wheelbase_L * -kappa);               /* Lenkwinkel, + = links */
  float fac = 1.0f / (1.0f + (speed / v->cfg.steer_speed_ref) * (speed / v->cfg.steer_speed_ref));
  float cmd = -delta_left / (v->cfg.max_steer_deg * TS_DEG2RAD * fac);
  cmd = ts_clampf(cmd, -1.0f, 1.0f);
  ap->steer += ts_clampf(cmd - ap->steer, -3.0f * dt, 3.0f * dt);
  in->steer = ap->steer;
}

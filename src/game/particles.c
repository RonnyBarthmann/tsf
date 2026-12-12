#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "game/particles.h"

static float rnd(ts_particles *ps) { ps->rng = ps->rng * 1664525u + 1013904223u; return (float)(ps->rng >> 8) / 16777216.0f; }
static float rnds(ts_particles *ps) { return rnd(ps) * 2.0f - 1.0f; }

void ts_particles_init(ts_particles *ps) { memset(ps, 0, sizeof *ps); ps->rng = 777u; }
void ts_particles_clear(ts_particles *ps) { uint32_t s = ps->rng; ts_particles_init(ps); ps->rng = s; }

void ts_particles_emit(ts_particles *ps, vec3 pos, vec3 vel, vec3 col, float life, float size0, float size1, float alpha, float drag, float buoy) {
  ts_particle *q = &ps->p[ps->next];
  ps->next = (ps->next + 1) % TS_MAX_PARTICLES;
  q->p = pos; q->v = vel; q->col = col; q->age = 0; q->life = life; q->size0 = size0; q->size1 = size1;
  q->a0 = alpha; q->drag = drag; q->buoy = buoy; q->active = 1;
}

static vec3 surf_dust_color(ts_surface s) {
  switch (s) {
    case SURF_GRASS:  return v3(0.30f, 0.27f, 0.16f);
    case SURF_DIRT:   return v3(0.42f, 0.32f, 0.20f);
    case SURF_GRAVEL: return v3(0.50f, 0.46f, 0.38f);
    default:          return v3(0.55f, 0.55f, 0.55f);
  }
}

void ts_particles_update(ts_particles *ps, const ts_vehicle *v, float dt) {
  if (dt > 0.1f) dt = 0.1f;
  /* ---- Simulation ---- */
  int cnt = 0;
  for (int i = 0; i < TS_MAX_PARTICLES; i++) {
    ts_particle *q = &ps->p[i];
    if (!q->active) continue;
    q->age += dt;
    if (q->age >= q->life) { q->active = 0; continue; }
    float damp = expf(-q->drag * dt);
    q->v = v3_scale(q->v, damp);
    q->v.y += q->buoy * dt;
    q->p = v3_madd(q->p, q->v, dt);
    cnt++;
  }
  ps->count = cnt;

  /* ---- Emission: Raeder ---- */
  const ts_body *tb = &v->body[0];
  for (int i = 0; i < v->nwheels && i < TS_MAX_WHEELS; i++) {
    const ts_wheel *w = &v->wheels[i];
    ps->acc[i] += 0;
    if (!w->contact || w->Fz < 500.0f) continue;
    const ts_body *b = &v->body[w->body];
    float spd = v3_len(b->vel);
    float slip = fabsf(w->slip_ratio) > fabsf(w->slip_angle) ? fabsf(w->slip_ratio) : fabsf(w->slip_angle);
    float rate = 0; vec3 col; float size0, size1, alpha, life;
    if (w->surf == SURF_ASPHALT) {
      float over = slip - 0.18f;
      if (over > 0 && spd > 1.5f) { rate = ts_clampf(over * 90.0f, 0, 60); col = v3(0.62f, 0.62f, 0.64f); size0 = 0.35f; size1 = 1.6f; alpha = 0.55f; life = 1.6f; }
    } else {
      /* Staub: Geschwindigkeit und Schlupf */
      float k = ts_clampf((spd - 2.0f) / 14.0f, 0, 1) * (w->surf == SURF_GRASS ? 0.5f : 1.0f);
      rate = 28.0f * k + (slip > 0.2f ? 20.0f : 0.0f) * (spd > 1.5f ? 1 : 0);
      col = surf_dust_color(w->surf); size0 = 0.4f; size1 = 2.2f; alpha = 0.45f; life = 1.8f;
    }
    if (rate <= 0) continue;
    ps->acc[i] += rate * dt;
    while (ps->acc[i] >= 1.0f) {
      ps->acc[i] -= 1.0f;
      vec3 p = v3_add(w->contact_pos, v3(rnds(ps) * 0.25f, 0.1f, rnds(ps) * 0.25f));
      vec3 vel = v3_add(v3_scale(b->vel, 0.25f), v3(rnds(ps) * 0.6f, 0.6f + rnd(ps) * 0.6f, rnds(ps) * 0.6f));
      ts_particles_emit(ps, p, vel, col, life * (0.7f + 0.6f * rnd(ps)), size0, size1, alpha, 1.2f, 0.25f);
    }
  }

  /* ---- Auspuff (Kamin hinten an der Kabine, rechte Seite = -X im Koerperraum) ---- */
  {
    float thr = v->throttle_f;
    float rate = 3.0f + 22.0f * thr * thr + (v->rpm > 0 ? 0 : 0);
    if (thr > 0.6f && v->speed < 12.0f) rate += 14.0f;     /* Beschleunigen = schwarzer Rauch */
    ps->acc[TS_MAX_WHEELS] += rate * dt;
    vec3 stack = ts_body_local_to_world(tb, v3(-1.15f, -v->cfg.cog_height + 3.5f, v->cfg.front_axle_z - 1.9f));
    float dark = ts_clampf(thr * 1.3f - 0.2f, 0.0f, 0.8f);
    vec3 col = v3(0.55f - 0.42f * dark, 0.55f - 0.42f * dark, 0.58f - 0.42f * dark);
    while (ps->acc[TS_MAX_WHEELS] >= 1.0f) {
      ps->acc[TS_MAX_WHEELS] -= 1.0f;
      vec3 vel = v3_add(v3_scale(tb->vel, 0.6f), v3(rnds(ps) * 0.3f, 1.6f + thr * 1.4f, rnds(ps) * 0.3f));
      ts_particles_emit(ps, v3_add(stack, v3(rnds(ps) * 0.05f, 0, rnds(ps) * 0.05f)), vel, col, 1.4f + 0.8f * rnd(ps), 0.2f, 1.3f, 0.5f + 0.2f * dark, 1.4f, 0.4f);
    }
  }
}

typedef struct { float d; int i; } sort_item;
static int cmp_far_first(const void *a, const void *b) {
  float da = ((const sort_item *)a)->d, db = ((const sort_item *)b)->d;
  return da < db ? 1 : (da > db ? -1 : 0);
}

int ts_particles_build(const ts_particles *ps, vec3 cam_pos, vec3 cam_right, vec3 cam_up,
                       ts_mesh_id quad, ts_tex_id puff, ts_instance *out, int max) {
  sort_item items[TS_MAX_PARTICLES]; int n = 0;
  for (int i = 0; i < TS_MAX_PARTICLES; i++) {
    if (!ps->p[i].active) continue;
    vec3 d = v3_sub(ps->p[i].p, cam_pos);
    items[n].d = v3_dot(d, d); items[n].i = i; n++;
  }
  qsort(items, (size_t)n, sizeof items[0], cmp_far_first);
  vec3 nrm = v3_cross(cam_right, cam_up);
  int m = 0;
  for (int k = 0; k < n && m < max; k++) {
    const ts_particle *q = &ps->p[items[k].i];
    float t = q->age / q->life;
    float size = q->size0 + (q->size1 - q->size0) * (1.0f - (1.0f - t) * (1.0f - t));
    float a = q->a0 * (1.0f - t) * (t < 0.1f ? t * 10.0f : 1.0f);
    mat4 M = m4_identity();
    M4(M, 0, 0) = cam_right.x * size; M4(M, 1, 0) = cam_right.y * size; M4(M, 2, 0) = cam_right.z * size;
    M4(M, 0, 1) = cam_up.x * size;    M4(M, 1, 1) = cam_up.y * size;    M4(M, 2, 1) = cam_up.z * size;
    M4(M, 0, 2) = nrm.x;              M4(M, 1, 2) = nrm.y;              M4(M, 2, 2) = nrm.z;
    M4(M, 0, 3) = q->p.x;             M4(M, 1, 3) = q->p.y;             M4(M, 2, 3) = q->p.z;
    ts_instance in = {quad, puff, M, v3_scale(q->col, 2.2f), TS_INST_VISIBLE | TS_INST_UNLIT | TS_INST_DOUBLE_SIDED | TS_INST_BLEND | TS_INST_NO_SHADOW, NULL, 0, a};
    out[m++] = in;
  }
  return m;
}

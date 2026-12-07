/* body.h - Starrkoerper, mat3, Kugelgelenk */
#ifndef TS_BODY_H
#define TS_BODY_H
#include "core/tsmath.h"

typedef struct { float m[9]; } mat3;   /* zeilenweise: m[r*3+c] */

static inline mat3 m3_zero(void) { mat3 r; memset(&r, 0, sizeof r); return r; }
static inline mat3 m3_identity(void) { mat3 r = m3_zero(); r.m[0] = r.m[4] = r.m[8] = 1; return r; }
static inline mat3 m3_mul(mat3 a, mat3 b) {
  mat3 r;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
    float s = 0; for (int k = 0; k < 3; k++) s += a.m[i * 3 + k] * b.m[k * 3 + j];
    r.m[i * 3 + j] = s;
  }
  return r;
}
static inline mat3 m3_transpose(mat3 a) {
  mat3 r; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[i * 3 + j] = a.m[j * 3 + i]; return r;
}
static inline vec3 m3_mulv(mat3 a, vec3 v) {
  return v3(a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z, a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
            a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z);
}
static inline mat3 m3_add(mat3 a, mat3 b) { mat3 r; for (int i = 0; i < 9; i++) r.m[i] = a.m[i] + b.m[i]; return r; }
static inline mat3 m3_scale(mat3 a, float s) { mat3 r; for (int i = 0; i < 9; i++) r.m[i] = a.m[i] * s; return r; }
static inline mat3 m3_skew(vec3 v) {
  mat3 r = m3_zero();
  r.m[1] = -v.z; r.m[2] = v.y; r.m[3] = v.z; r.m[5] = -v.x; r.m[6] = -v.y; r.m[7] = v.x;
  return r;
}
static inline mat3 m3_from_quat(quat q) {
  mat4 m = q_to_m4(q); mat3 r;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[i * 3 + j] = M4(m, i, j);
  return r;
}
static inline mat3 m3_inverse(mat3 a) {
  const float *m = a.m;
  float c00 = m[4] * m[8] - m[5] * m[7], c01 = m[5] * m[6] - m[3] * m[8], c02 = m[3] * m[7] - m[4] * m[6];
  float det = m[0] * c00 + m[1] * c01 + m[2] * c02;
  if (fabsf(det) < 1e-20f) return m3_identity();
  float id = 1.0f / det; mat3 r;
  r.m[0] = c00 * id; r.m[1] = (m[2] * m[7] - m[1] * m[8]) * id; r.m[2] = (m[1] * m[5] - m[2] * m[4]) * id;
  r.m[3] = c01 * id; r.m[4] = (m[0] * m[8] - m[2] * m[6]) * id; r.m[5] = (m[2] * m[3] - m[0] * m[5]) * id;
  r.m[6] = c02 * id; r.m[7] = (m[1] * m[6] - m[0] * m[7]) * id; r.m[8] = (m[0] * m[4] - m[1] * m[3]) * id;
  return r;
}

typedef struct {
  float mass, inv_mass;
  vec3 inertia, inv_inertia;   /* Hauptachsen (Koerperraum) */
  vec3 pos;                    /* Schwerpunkt, Welt */
  quat q;
  vec3 vel, omega;             /* Welt */
  vec3 force, torque;          /* Akkumulatoren (Welt) */
  mat3 R;                      /* Koerper->Welt */
  mat3 inv_I_world;
} ts_body;

void ts_body_init_box(ts_body *b, float mass, vec3 size_full, vec3 pos, float yaw);
void ts_body_update_derived(ts_body *b);
static inline vec3 ts_body_local_to_world(const ts_body *b, vec3 p) { return v3_add(b->pos, m3_mulv(b->R, p)); }
static inline vec3 ts_body_dir_to_world(const ts_body *b, vec3 d) { return m3_mulv(b->R, d); }
static inline vec3 ts_body_point_vel(const ts_body *b, vec3 world_point) {
  return v3_add(b->vel, v3_cross(b->omega, v3_sub(world_point, b->pos)));
}
void ts_body_apply_force(ts_body *b, vec3 f, vec3 world_point);
void ts_body_apply_impulse(ts_body *b, vec3 j, vec3 world_point);
void ts_body_integrate_velocity(ts_body *b, float dt, vec3 gravity);
void ts_body_integrate_position(ts_body *b, float dt);
vec3 ts_body_forward(const ts_body *b);
vec3 ts_body_up(const ts_body *b);
vec3 ts_body_right(const ts_body *b);

/* Kugelgelenk zwischen a (Anker la) und b (Anker lb) */
typedef struct { ts_body *a, *b; vec3 la, lb; float beta; } ts_ball_joint;
void ts_ball_joint_solve(ts_ball_joint *j, float dt);

#endif

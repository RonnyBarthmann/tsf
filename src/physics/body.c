#include <string.h>
#include "physics/body.h"

void ts_body_update_derived(ts_body *b) {
  b->R = m3_from_quat(b->q);
  mat3 D = m3_zero();
  D.m[0] = b->inv_inertia.x; D.m[4] = b->inv_inertia.y; D.m[8] = b->inv_inertia.z;
  b->inv_I_world = m3_mul(m3_mul(b->R, D), m3_transpose(b->R));
}

void ts_body_init_box(ts_body *b, float mass, vec3 size, vec3 pos, float yaw) {
  memset(b, 0, sizeof *b);
  b->mass = mass; b->inv_mass = mass > 0 ? 1.0f / mass : 0;
  float k = mass / 12.0f;
  b->inertia = v3(k * (size.y * size.y + size.z * size.z), k * (size.x * size.x + size.z * size.z),
                  k * (size.x * size.x + size.y * size.y));
  b->inv_inertia = v3(1.0f / b->inertia.x, 1.0f / b->inertia.y, 1.0f / b->inertia.z);
  b->pos = pos;
  b->q = q_axis_angle(v3(0, 1, 0), yaw);
  ts_body_update_derived(b);
}

void ts_body_apply_force(ts_body *b, vec3 f, vec3 p) {
  b->force = v3_add(b->force, f);
  b->torque = v3_add(b->torque, v3_cross(v3_sub(p, b->pos), f));
}
void ts_body_apply_impulse(ts_body *b, vec3 j, vec3 p) {
  b->vel = v3_madd(b->vel, j, b->inv_mass);
  b->omega = v3_add(b->omega, m3_mulv(b->inv_I_world, v3_cross(v3_sub(p, b->pos), j)));
}

void ts_body_integrate_velocity(ts_body *b, float dt, vec3 g) {
  b->vel = v3_add(b->vel, v3_scale(v3_madd(g, b->force, b->inv_mass), dt));
  /* Gyro-Term: w x (I w) im Koerperraum (stabilisiert grobe Rotation) */
  mat3 Rt = m3_transpose(b->R);
  vec3 wb = m3_mulv(Rt, b->omega);
  vec3 Iw = v3(b->inertia.x * wb.x, b->inertia.y * wb.y, b->inertia.z * wb.z);
  vec3 gyro = m3_mulv(b->R, v3_cross(wb, Iw));
  vec3 tq = v3_sub(b->torque, gyro);
  b->omega = v3_add(b->omega, v3_scale(m3_mulv(b->inv_I_world, tq), dt));
  b->force = v3_zero(); b->torque = v3_zero();
}

void ts_body_integrate_position(ts_body *b, float dt) {
  b->pos = v3_madd(b->pos, b->vel, dt);
  b->q = q_integrate(b->q, b->omega, dt);
  ts_body_update_derived(b);
}

vec3 ts_body_forward(const ts_body *b) { return v3(b->R.m[2], b->R.m[5], b->R.m[8]); }
vec3 ts_body_up(const ts_body *b)      { return v3(b->R.m[1], b->R.m[4], b->R.m[7]); }
/* rechts = forward x up (Rechtssystem) -> -X Spalte */
vec3 ts_body_right(const ts_body *b)   { return v3(-b->R.m[0], -b->R.m[3], -b->R.m[6]); }

void ts_ball_joint_solve(ts_ball_joint *j, float dt) {
  ts_body *a = j->a, *b = j->b;
  vec3 ra = m3_mulv(a->R, j->la), rb = m3_mulv(b->R, j->lb);
  vec3 pa = v3_add(a->pos, ra), pb = v3_add(b->pos, rb);
  vec3 vrel = v3_sub(v3_add(a->vel, v3_cross(a->omega, ra)), v3_add(b->vel, v3_cross(b->omega, rb)));
  vec3 err = v3_sub(pa, pb);
  float beta = j->beta > 0 ? j->beta : 0.2f;
  vec3 rhs = v3_neg(v3_add(vrel, v3_scale(err, beta / dt)));
  mat3 sa = m3_skew(ra), sb = m3_skew(rb);
  mat3 K = m3_scale(m3_identity(), a->inv_mass + b->inv_mass);
  K = m3_add(K, m3_scale(m3_mul(m3_mul(sa, a->inv_I_world), sa), -1.0f));
  K = m3_add(K, m3_scale(m3_mul(m3_mul(sb, b->inv_I_world), sb), -1.0f));
  vec3 P = m3_mulv(m3_inverse(K), rhs);
  ts_body_apply_impulse(a, P, pa);
  ts_body_apply_impulse(b, v3_neg(P), pb);
}

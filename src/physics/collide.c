#include <float.h>
#include "physics/collide.h"

ts_obb ts_obb_from_body(const ts_body *b, vec3 half, vec3 offset) {
  ts_obb o;
  o.c = v3_add(b->pos, m3_mulv(b->R, offset));
  o.R = b->R; o.half = half;
  return o;
}

static vec3 obb_axis(const ts_obb *o, int i) { return v3(o->R.m[i], o->R.m[3 + i], o->R.m[6 + i]); }

static float obb_extent(const ts_obb *o, vec3 axis) {
  return o->half.x * fabsf(v3_dot(obb_axis(o, 0), axis)) + o->half.y * fabsf(v3_dot(obb_axis(o, 1), axis)) +
         o->half.z * fabsf(v3_dot(obb_axis(o, 2), axis));
}

static int point_in_obb(const ts_obb *o, vec3 p, float margin) {
  vec3 d = v3_sub(p, o->c);
  return fabsf(v3_dot(d, obb_axis(o, 0))) <= o->half.x + margin && fabsf(v3_dot(d, obb_axis(o, 1))) <= o->half.y + margin &&
         fabsf(v3_dot(d, obb_axis(o, 2))) <= o->half.z + margin;
}

static void obb_vertices(const ts_obb *o, vec3 out[8]) {
  for (int k = 0; k < 8; k++) {
    float sx = (k & 1) ? 1 : -1, sy = (k & 2) ? 1 : -1, sz = (k & 4) ? 1 : -1;
    vec3 p = o->c;
    p = v3_madd(p, obb_axis(o, 0), sx * o->half.x);
    p = v3_madd(p, obb_axis(o, 1), sy * o->half.y);
    p = v3_madd(p, obb_axis(o, 2), sz * o->half.z);
    out[k] = p;
  }
}

int ts_obb_test(const ts_obb *a, const ts_obb *b, ts_contact *out) {
  vec3 axes[15]; int na = 0;
  for (int i = 0; i < 3; i++) axes[na++] = obb_axis(a, i);
  for (int i = 0; i < 3; i++) axes[na++] = obb_axis(b, i);
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
    vec3 c = v3_cross(obb_axis(a, i), obb_axis(b, j));
    float l = v3_len(c);
    if (l > 1e-4f) axes[na++] = v3_scale(c, 1.0f / l);
  }
  vec3 d = v3_sub(b->c, a->c);
  float best = FLT_MAX; vec3 bn = v3(0, 1, 0);
  for (int i = 0; i < na; i++) {
    float dist = v3_dot(d, axes[i]);
    float ov = obb_extent(a, axes[i]) + obb_extent(b, axes[i]) - fabsf(dist);
    if (ov < 0) return 0;
    /* Kantenachsen leicht benachteiligen, damit Flaechenkontakt bevorzugt wird */
    float score = ov * (i >= 6 ? 1.05f : 1.0f);
    if (score < best) { best = score; bn = dist < 0 ? v3_neg(axes[i]) : axes[i]; }
  }
  /* Kontaktpunkt: Mittel der Eckpunkte von B in A (bzw. umgekehrt) */
  vec3 va[8], vb[8], sum = v3_zero(); int n = 0;
  obb_vertices(a, va); obb_vertices(b, vb);
  for (int k = 0; k < 8; k++) if (point_in_obb(a, vb[k], 0.02f)) { sum = v3_add(sum, vb[k]); n++; }
  for (int k = 0; k < 8; k++) if (point_in_obb(b, va[k], 0.02f)) { sum = v3_add(sum, va[k]); n++; }
  vec3 pt = n ? v3_scale(sum, 1.0f / n) : v3_scale(v3_add(a->c, b->c), 0.5f);
  out->normal = bn; out->depth = best; out->point = pt;
  return 1;
}

int ts_circle_obb_test(vec3 c, float r, const ts_obb *box, ts_contact *out) {
  vec3 d = v3_sub(c, box->c);
  /* Hoehenbereich: Baum ignoriert, wenn Box komplett darueber/darunter */
  float dy = v3_dot(d, obb_axis(box, 1));
  (void)dy;
  vec3 ax = obb_axis(box, 0), az = obb_axis(box, 2);
  float lx = v3_dot(d, ax), lz = v3_dot(d, az);
  float cx = ts_clampf(lx, -box->half.x, box->half.x), cz = ts_clampf(lz, -box->half.z, box->half.z);
  float dx = lx - cx, dz = lz - cz;
  float dist2 = dx * dx + dz * dz;
  if (dist2 >= r * r) return 0;
  vec3 closest = v3_add(box->c, v3_add(v3_scale(ax, cx), v3_scale(az, cz)));
  vec3 n;
  float dist = sqrtf(dist2);
  if (dist > 1e-5f) n = v3_add(v3_scale(ax, dx), v3_scale(az, dz)), n = v3_norm(v3(n.x, 0, n.z));
  else { vec3 e = v3_sub(c, box->c); n = v3_norm(v3(e.x, 0, e.z)); }
  /* normal: vom Kreis (A) zur Box (B) = -n (n zeigt von Box zum Kreis) */
  out->normal = v3_neg(n);
  out->depth = r - dist;
  out->point = closest;
  return 1;
}

void ts_resolve_contact(ts_body *a, ts_body *b, const ts_contact *c, float e, float mu) {
  vec3 n = c->normal;
  float ima = a->inv_mass, imb = b ? b->inv_mass : 0;
  vec3 ra = v3_sub(c->point, a->pos);
  vec3 rb = b ? v3_sub(c->point, b->pos) : v3_zero();
  vec3 va = v3_add(a->vel, v3_cross(a->omega, ra));
  vec3 vb = b ? v3_add(b->vel, v3_cross(b->omega, rb)) : v3_zero();
  vec3 vr = v3_sub(vb, va);
  float vn = v3_dot(vr, n);

  /* Positionskorrektur (weich) */
  float slop = 0.01f, perc = 0.6f;
  float corr = fmaxf(c->depth - slop, 0) * perc / (ima + imb);
  a->pos = v3_madd(a->pos, n, -corr * ima);
  if (b) b->pos = v3_madd(b->pos, n, corr * imb);

  if (vn > 0) return;   /* trennen sich bereits */
  vec3 raxn = v3_cross(ra, n), rbxn = v3_cross(rb, n);
  float k = ima + imb + v3_dot(raxn, m3_mulv(a->inv_I_world, raxn)) +
            (b ? v3_dot(rbxn, m3_mulv(b->inv_I_world, rbxn)) : 0);
  float jn = -(1.0f + e) * vn / k;
  vec3 J = v3_scale(n, jn);
  ts_body_apply_impulse(a, v3_neg(J), c->point);
  if (b) ts_body_apply_impulse(b, J, c->point);

  /* Reibung */
  vec3 t = v3_sub(vr, v3_scale(n, vn));
  float tl = v3_len(t);
  if (tl > 1e-4f) {
    t = v3_scale(t, 1.0f / tl);
    vec3 raxt = v3_cross(ra, t), rbxt = v3_cross(rb, t);
    float kt = ima + imb + v3_dot(raxt, m3_mulv(a->inv_I_world, raxt)) +
               (b ? v3_dot(rbxt, m3_mulv(b->inv_I_world, rbxt)) : 0);
    float jt = -tl / kt;
    float lim = mu * jn;
    jt = ts_clampf(jt, -lim, lim);
    vec3 Jt = v3_scale(t, jt);
    ts_body_apply_impulse(a, v3_neg(Jt), c->point);
    if (b) ts_body_apply_impulse(b, Jt, c->point);
  }
}

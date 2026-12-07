/* tsmath.h - header-only Mathe-Bibliothek (C11)
 * Koordinaten: rechtshaendig, Y oben. mat4 ist spaltenweise (m[col*4+row]).
 * Yaw A = Drehung um Y; Vorwaerts bei Yaw 0 ist -Z... hier: +Z (siehe ts_yaw_dir). */
#ifndef TSMATH_H
#define TSMATH_H
#include <math.h>
#include <string.h>

#define TS_PI 3.14159265358979323846f
#define TS_DEG2RAD (TS_PI / 180.0f)

typedef struct { float x, y; } vec2;
typedef struct { float x, y, z; } vec3;
typedef struct { float x, y, z, w; } vec4;
typedef struct { float m[16]; } mat4;
typedef struct { float x, y, z, w; } quat;

static inline float ts_clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float ts_lerpf(float a, float b, float t) { return a + (b - a) * t; }
static inline float ts_minf(float a, float b) { return a < b ? a : b; }
static inline float ts_maxf(float a, float b) { return a > b ? a : b; }
static inline float ts_signf(float a) { return a < 0 ? -1.0f : 1.0f; }

/* ---------- vec2 ---------- */
static inline vec2 v2(float x, float y) { vec2 r = {x, y}; return r; }
static inline vec2 v2_add(vec2 a, vec2 b) { return v2(a.x + b.x, a.y + b.y); }
static inline vec2 v2_sub(vec2 a, vec2 b) { return v2(a.x - b.x, a.y - b.y); }
static inline vec2 v2_scale(vec2 a, float s) { return v2(a.x * s, a.y * s); }
static inline float v2_dot(vec2 a, vec2 b) { return a.x * b.x + a.y * b.y; }
static inline float v2_len(vec2 a) { return sqrtf(v2_dot(a, a)); }

/* ---------- vec3 ---------- */
static inline vec3 v3(float x, float y, float z) { vec3 r = {x, y, z}; return r; }
static inline vec3 v3_zero(void) { return v3(0, 0, 0); }
static inline vec3 v3_add(vec3 a, vec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline vec3 v3_sub(vec3 a, vec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline vec3 v3_scale(vec3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline vec3 v3_mul(vec3 a, vec3 b) { return v3(a.x * b.x, a.y * b.y, a.z * b.z); }
static inline vec3 v3_neg(vec3 a) { return v3(-a.x, -a.y, -a.z); }
static inline float v3_dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline vec3 v3_cross(vec3 a, vec3 b) {
  return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float v3_len2(vec3 a) { return v3_dot(a, a); }
static inline float v3_len(vec3 a) { return sqrtf(v3_dot(a, a)); }
static inline vec3 v3_norm(vec3 a) {
  float l = v3_len(a);
  return l > 1e-12f ? v3_scale(a, 1.0f / l) : v3(0, 0, 0);
}
static inline vec3 v3_lerp(vec3 a, vec3 b, float t) {
  return v3(ts_lerpf(a.x, b.x, t), ts_lerpf(a.y, b.y, t), ts_lerpf(a.z, b.z, t));
}
static inline vec3 v3_madd(vec3 a, vec3 b, float s) { return v3(a.x + b.x * s, a.y + b.y * s, a.z + b.z * s); }

/* ---------- vec4 ---------- */
static inline vec4 v4(float x, float y, float z, float w) { vec4 r = {x, y, z, w}; return r; }
static inline vec4 v4_from3(vec3 a, float w) { return v4(a.x, a.y, a.z, w); }
static inline vec3 v4_xyz(vec4 a) { return v3(a.x, a.y, a.z); }
static inline vec4 v4_lerp(vec4 a, vec4 b, float t) {
  return v4(ts_lerpf(a.x, b.x, t), ts_lerpf(a.y, b.y, t), ts_lerpf(a.z, b.z, t), ts_lerpf(a.w, b.w, t));
}

/* ---------- mat4 (column-major) ---------- */
#define M4(mat_, row_, col_) ((mat_).m[(col_) * 4 + (row_)])

static inline mat4 m4_identity(void) {
  mat4 r; memset(&r, 0, sizeof r);
  r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
  return r;
}
static inline mat4 m4_mul(mat4 a, mat4 b) {
  mat4 r;
  for (int c = 0; c < 4; c++)
    for (int rr = 0; rr < 4; rr++) {
      float s = 0;
      for (int k = 0; k < 4; k++) s += M4(a, rr, k) * M4(b, k, c);
      M4(r, rr, c) = s;
    }
  return r;
}
static inline vec4 m4_mul_v4(mat4 m, vec4 v) {
  return v4(M4(m, 0, 0) * v.x + M4(m, 0, 1) * v.y + M4(m, 0, 2) * v.z + M4(m, 0, 3) * v.w,
            M4(m, 1, 0) * v.x + M4(m, 1, 1) * v.y + M4(m, 1, 2) * v.z + M4(m, 1, 3) * v.w,
            M4(m, 2, 0) * v.x + M4(m, 2, 1) * v.y + M4(m, 2, 2) * v.z + M4(m, 2, 3) * v.w,
            M4(m, 3, 0) * v.x + M4(m, 3, 1) * v.y + M4(m, 3, 2) * v.z + M4(m, 3, 3) * v.w);
}
static inline vec3 m4_point(mat4 m, vec3 p) { return v4_xyz(m4_mul_v4(m, v4_from3(p, 1.0f))); }
static inline vec3 m4_dir(mat4 m, vec3 d) { return v4_xyz(m4_mul_v4(m, v4_from3(d, 0.0f))); }

static inline mat4 m4_translate(vec3 t) {
  mat4 r = m4_identity();
  M4(r, 0, 3) = t.x; M4(r, 1, 3) = t.y; M4(r, 2, 3) = t.z;
  return r;
}
static inline mat4 m4_scale(vec3 s) {
  mat4 r = m4_identity();
  M4(r, 0, 0) = s.x; M4(r, 1, 1) = s.y; M4(r, 2, 2) = s.z;
  return r;
}
static inline mat4 m4_rot_y(float a) {
  mat4 r = m4_identity(); float c = cosf(a), s = sinf(a);
  M4(r, 0, 0) = c;  M4(r, 0, 2) = s;
  M4(r, 2, 0) = -s; M4(r, 2, 2) = c;
  return r;
}
static inline mat4 m4_rot_x(float a) {
  mat4 r = m4_identity(); float c = cosf(a), s = sinf(a);
  M4(r, 1, 1) = c; M4(r, 1, 2) = -s;
  M4(r, 2, 1) = s; M4(r, 2, 2) = c;
  return r;
}
static inline mat4 m4_rot_z(float a) {
  mat4 r = m4_identity(); float c = cosf(a), s = sinf(a);
  M4(r, 0, 0) = c; M4(r, 0, 1) = -s;
  M4(r, 1, 0) = s; M4(r, 1, 1) = c;
  return r;
}
static inline mat4 m4_transpose(mat4 a) {
  mat4 r;
  for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) M4(r, i, j) = M4(a, j, i);
  return r;
}
/* Allgemeine Inverse (Gauss-Jordan) */
static inline mat4 m4_inverse(mat4 a) {
  float aug[4][8];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) { aug[i][j] = M4(a, i, j); aug[i][4 + j] = (i == j) ? 1.0f : 0.0f; }
  }
  for (int c = 0; c < 4; c++) {
    int piv = c; float best = fabsf(aug[c][c]);
    for (int r = c + 1; r < 4; r++) if (fabsf(aug[r][c]) > best) { best = fabsf(aug[r][c]); piv = r; }
    if (best < 1e-12f) return m4_identity();
    if (piv != c) for (int j = 0; j < 8; j++) { float t = aug[c][j]; aug[c][j] = aug[piv][j]; aug[piv][j] = t; }
    float inv = 1.0f / aug[c][c];
    for (int j = 0; j < 8; j++) aug[c][j] *= inv;
    for (int r = 0; r < 4; r++) if (r != c) {
      float f = aug[r][c];
      if (f != 0.0f) for (int j = 0; j < 8; j++) aug[r][j] -= f * aug[c][j];
    }
  }
  mat4 r;
  for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) M4(r, i, j) = aug[i][4 + j];
  return r;
}
/* Rechtshaendige Kamera blickt entlang -Z im View-Space. Clip-Raum z in [-w, w]. */
static inline mat4 m4_perspective(float fovy, float aspect, float zn, float zf) {
  float f = 1.0f / tanf(fovy * 0.5f);
  mat4 r; memset(&r, 0, sizeof r);
  M4(r, 0, 0) = f / aspect;
  M4(r, 1, 1) = f;
  M4(r, 2, 2) = (zf + zn) / (zn - zf);
  M4(r, 2, 3) = (2.0f * zf * zn) / (zn - zf);
  M4(r, 3, 2) = -1.0f;
  return r;
}
static inline mat4 m4_ortho(float l, float r_, float b, float t, float zn, float zf) {
  mat4 r = m4_identity();
  M4(r, 0, 0) = 2.0f / (r_ - l);  M4(r, 0, 3) = -(r_ + l) / (r_ - l);
  M4(r, 1, 1) = 2.0f / (t - b);   M4(r, 1, 3) = -(t + b) / (t - b);
  M4(r, 2, 2) = -2.0f / (zf - zn); M4(r, 2, 3) = -(zf + zn) / (zf - zn);
  return r;
}
static inline mat4 m4_look_at(vec3 eye, vec3 target, vec3 up) {
  vec3 f = v3_norm(v3_sub(target, eye));
  vec3 s = v3_norm(v3_cross(f, up));
  vec3 u = v3_cross(s, f);
  mat4 r = m4_identity();
  M4(r, 0, 0) = s.x;  M4(r, 0, 1) = s.y;  M4(r, 0, 2) = s.z;
  M4(r, 1, 0) = u.x;  M4(r, 1, 1) = u.y;  M4(r, 1, 2) = u.z;
  M4(r, 2, 0) = -f.x; M4(r, 2, 1) = -f.y; M4(r, 2, 2) = -f.z;
  M4(r, 0, 3) = -v3_dot(s, eye);
  M4(r, 1, 3) = -v3_dot(u, eye);
  M4(r, 2, 3) = v3_dot(f, eye);
  return r;
}
/* Normalenmatrix-Ersatz: inverse-transpose, obere 3x3 (als mat4) */
static inline mat4 m4_normal_matrix(mat4 m) { return m4_transpose(m4_inverse(m)); }

/* ---------- quat ---------- */
static inline quat q_identity(void) { quat q = {0, 0, 0, 1}; return q; }
static inline quat q_mul(quat a, quat b) {
  quat r = {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
  return r;
}
static inline quat q_axis_angle(vec3 axis, float ang) {
  float s = sinf(ang * 0.5f); vec3 a = v3_norm(axis);
  quat q = {a.x * s, a.y * s, a.z * s, cosf(ang * 0.5f)}; return q;
}
static inline quat q_norm(quat q) {
  float l = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (l < 1e-12f) return q_identity();
  float i = 1.0f / l; quat r = {q.x * i, q.y * i, q.z * i, q.w * i}; return r;
}
static inline quat q_conj(quat q) { quat r = {-q.x, -q.y, -q.z, q.w}; return r; }
static inline vec3 q_rotate(quat q, vec3 v) {
  vec3 u = v3(q.x, q.y, q.z);
  vec3 t = v3_scale(v3_cross(u, v), 2.0f);
  return v3_add(v3_add(v, v3_scale(t, q.w)), v3_cross(u, t));
}
static inline mat4 q_to_m4(quat q) {
  mat4 r = m4_identity();
  float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
  float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
  float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
  M4(r, 0, 0) = 1 - 2 * (yy + zz); M4(r, 0, 1) = 2 * (xy - wz);     M4(r, 0, 2) = 2 * (xz + wy);
  M4(r, 1, 0) = 2 * (xy + wz);     M4(r, 1, 1) = 1 - 2 * (xx + zz); M4(r, 1, 2) = 2 * (yz - wx);
  M4(r, 2, 0) = 2 * (xz - wy);     M4(r, 2, 1) = 2 * (yz + wx);     M4(r, 2, 2) = 1 - 2 * (xx + yy);
  return r;
}
/* Integriert Winkelgeschwindigkeit w (rad/s, Weltkoordinaten) ueber dt */
static inline quat q_integrate(quat q, vec3 w, float dt) {
  quat wq = {w.x, w.y, w.z, 0};
  quat d = q_mul(wq, q);
  quat r = {q.x + 0.5f * dt * d.x, q.y + 0.5f * dt * d.y, q.z + 0.5f * dt * d.z, q.w + 0.5f * dt * d.w};
  return q_norm(r);
}

/* Yaw: Vorwaerts bei Yaw A = (sin A, 0, cos A); rechts = forward x up = (-cos A, 0, sin A).
 * Positiver Yaw dreht nach LINKS (Rechtssystem, Drehung um +Y). */
static inline vec3 ts_yaw_dir(float yaw) { return v3(sinf(yaw), 0, cosf(yaw)); }
static inline vec3 ts_yaw_right(float yaw) { return v3(-cosf(yaw), 0, sinf(yaw)); }

/* ---------- Hermite-Spline fuer Strassen ----------
 * Zwei Endpunkte (pos, yaw). Tangentenlaenge = Abstand * tension (Standard 1.0). */
typedef struct { vec3 p0, p1, t0, t1; } hermite3;

static inline hermite3 hermite_from_endpoints(vec3 p0, float yaw0, vec3 p1, float yaw1, float tension) {
  float d = v3_len(v3_sub(p1, p0)) * tension;
  hermite3 h;
  h.p0 = p0; h.p1 = p1;
  h.t0 = v3_scale(ts_yaw_dir(yaw0), d);
  h.t1 = v3_scale(ts_yaw_dir(yaw1), d);
  return h;
}
static inline vec3 hermite_eval(const hermite3 *h, float t) {
  float t2 = t * t, t3 = t2 * t;
  float a = 2 * t3 - 3 * t2 + 1, b = t3 - 2 * t2 + t, c = -2 * t3 + 3 * t2, d = t3 - t2;
  return v3(a * h->p0.x + b * h->t0.x + c * h->p1.x + d * h->t1.x,
            a * h->p0.y + b * h->t0.y + c * h->p1.y + d * h->t1.y,
            a * h->p0.z + b * h->t0.z + c * h->p1.z + d * h->t1.z);
}
static inline vec3 hermite_tangent(const hermite3 *h, float t) {
  float t2 = t * t;
  float a = 6 * t2 - 6 * t, b = 3 * t2 - 4 * t + 1, c = -6 * t2 + 6 * t, d = 3 * t2 - 2 * t;
  return v3(a * h->p0.x + b * h->t0.x + c * h->p1.x + d * h->t1.x,
            a * h->p0.y + b * h->t0.y + c * h->p1.y + d * h->t1.y,
            a * h->p0.z + b * h->t0.z + c * h->p1.z + d * h->t1.z);
}
/* Seitenvektor (waagerecht, nach rechts) am Parameter t */
static inline vec3 hermite_right(const hermite3 *h, float t) {
  vec3 tg = hermite_tangent(h, t);
  vec3 r = v3_cross(tg, v3(0, 1, 0));
  return v3_norm(v3(r.x, 0, r.z));
}
/* Grobe Bogenlaenge per Abtastung */
static inline float hermite_length(const hermite3 *h, int steps) {
  float len = 0; vec3 prev = h->p0;
  for (int i = 1; i <= steps; i++) {
    vec3 p = hermite_eval(h, (float)i / steps);
    len += v3_len(v3_sub(p, prev)); prev = p;
  }
  return len;
}

#endif

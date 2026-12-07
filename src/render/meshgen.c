#include <stdlib.h>
#include <string.h>
#include "render/meshgen.h"
#include "core/util.h"

void mb_init(ts_meshbuf *b) { memset(b, 0, sizeof *b); }
void mb_free(ts_meshbuf *b) { free(b->v); free(b->i); memset(b, 0, sizeof *b); }
void mb_clear(ts_meshbuf *b) { b->nv = 0; b->ni = 0; }

uint32_t mb_vertex(ts_meshbuf *b, vec3 pos, vec3 normal, vec2 uv, vec3 col) {
  ts_vertex v = {pos, normal, uv, col};
  TS_ARR_PUSH(b->v, b->nv, b->capv, v);
  return b->nv - 1;
}
void mb_tri(ts_meshbuf *b, uint32_t a, uint32_t b_, uint32_t c) {
  TS_ARR_PUSH(b->i, b->ni, b->capi, a);
  TS_ARR_PUSH(b->i, b->ni, b->capi, b_);
  TS_ARR_PUSH(b->i, b->ni, b->capi, c);
}
void mb_quad(ts_meshbuf *b, uint32_t a, uint32_t b_, uint32_t c, uint32_t d) {
  mb_tri(b, a, b_, c);
  mb_tri(b, a, c, d);
}

static void box_face(ts_meshbuf *b, vec3 c, vec3 n, vec3 u, vec3 col, float su, float sv, float uvs) {
  /* u: halbe Ausdehnung in Tangentenrichtung (Vektor), v = n x u normiert * sv */
  vec3 v = v3_scale(v3_norm(v3_cross(n, u)), sv);
  float lu = v3_len(u) * 2.0f * uvs, lv = sv * 2.0f * uvs;
  uint32_t i0 = mb_vertex(b, v3_sub(v3_sub(c, u), v), n, v2(0, 0), col);
  uint32_t i1 = mb_vertex(b, v3_sub(v3_add(c, u), v), n, v2(lu, 0), col);
  uint32_t i2 = mb_vertex(b, v3_add(v3_add(c, u), v), n, v2(lu, lv), col);
  uint32_t i3 = mb_vertex(b, v3_add(v3_sub(c, u), v), n, v2(0, lv), col);
  (void)su;
  mb_quad(b, i0, i1, i2, i3);
}

void mb_box(ts_meshbuf *b, vec3 c, vec3 h, vec3 col, float uvs) {
  box_face(b, v3_add(c, v3(h.x, 0, 0)), v3(1, 0, 0), v3(0, 0, h.z), col, 0, h.y, uvs);
  box_face(b, v3_add(c, v3(-h.x, 0, 0)), v3(-1, 0, 0), v3(0, 0, -h.z), col, 0, h.y, uvs);
  box_face(b, v3_add(c, v3(0, h.y, 0)), v3(0, 1, 0), v3(h.x, 0, 0), col, 0, h.z, uvs);
  box_face(b, v3_add(c, v3(0, -h.y, 0)), v3(0, -1, 0), v3(-h.x, 0, 0), col, 0, h.z, uvs);
  box_face(b, v3_add(c, v3(0, 0, h.z)), v3(0, 0, 1), v3(-h.x, 0, 0), col, 0, h.y, uvs);
  box_face(b, v3_add(c, v3(0, 0, -h.z)), v3(0, 0, -1), v3(h.x, 0, 0), col, 0, h.y, uvs);
}

void mb_grid(ts_meshbuf *b, float x0, float z0, float sx, float sz, float y, int nx, int nz, float uvs, vec3 col) {
  uint32_t base = b->nv;
  for (int j = 0; j <= nz; j++)
    for (int i = 0; i <= nx; i++) {
      float x = x0 + sx * i / nx, z = z0 + sz * j / nz;
      mb_vertex(b, v3(x, y, z), v3(0, 1, 0), v2(x * uvs, z * uvs), col);
    }
  for (int j = 0; j < nz; j++)
    for (int i = 0; i < nx; i++) {
      uint32_t a = base + j * (nx + 1) + i, bb = a + 1, d = a + (nx + 1), cc = d + 1;
      /* CCW von oben (+Y): a(x,z) -> d(x,z+) -> cc -> bb */
      mb_quad(b, a, d, cc, bb);
    }
}

void mb_cylinder_x(ts_meshbuf *b, vec3 c, float radius, float length, int segs, vec3 col) {
  float hl = length * 0.5f;
  /* Mantel */
  uint32_t base = b->nv;
  for (int i = 0; i <= segs; i++) {
    float a = 2.0f * TS_PI * i / segs;
    float cy = cosf(a), sz = sinf(a);
    vec3 n = v3(0, cy, sz);
    float u = (float)i / segs * 4.0f;
    mb_vertex(b, v3(c.x - hl, c.y + cy * radius, c.z + sz * radius), n, v2(u, 0), col);
    mb_vertex(b, v3(c.x + hl, c.y + cy * radius, c.z + sz * radius), n, v2(u, 1), col);
  }
  for (int i = 0; i < segs; i++) {
    uint32_t a0 = base + i * 2, a1 = a0 + 1, b0 = a0 + 2, b1 = a0 + 3;
    /* von aussen gesehen CCW */
    mb_quad(b, a0, b0, b1, a1);
  }
  /* Kappen */
  for (int side = 0; side < 2; side++) {
    float sx = side ? 1.0f : -1.0f;
    uint32_t ctr = mb_vertex(b, v3(c.x + sx * hl, c.y, c.z), v3(sx, 0, 0), v2(0.5f, 0.5f), col);
    uint32_t first = b->nv;
    for (int i = 0; i <= segs; i++) {
      float a = 2.0f * TS_PI * i / segs;
      float cy = cosf(a), sz = sinf(a);
      mb_vertex(b, v3(c.x + sx * hl, c.y + cy * radius, c.z + sz * radius), v3(sx, 0, 0),
                v2(0.5f + 0.5f * cy, 0.5f + 0.5f * sz), col);
    }
    for (int i = 0; i < segs; i++) {
      if (side) mb_tri(b, ctr, first + i + 1, first + i);   /* +X: von aussen CCW */
      else mb_tri(b, ctr, first + i, first + i + 1);
    }
  }
}

ts_mesh_id mb_upload(const ts_meshbuf *b, const ts_backend *be, ts_renderer *r) {
  ts_mesh_desc d = {b->v, b->nv, b->i, b->ni};
  return be->mesh_create(r, &d);
}

float *tex_make_checker(int size, int cells, vec3 a, vec3 b) {
  float *t = ts_xmalloc((size_t)size * size * 3 * sizeof(float));
  int cs = size / cells; if (cs < 1) cs = 1;
  for (int y = 0; y < size; y++)
    for (int x = 0; x < size; x++) {
      int k = ((x / cs) + (y / cs)) & 1;
      vec3 c = k ? b : a;
      float *p = &t[((size_t)y * size + x) * 3];
      p[0] = c.x; p[1] = c.y; p[2] = c.z;
    }
  return t;
}

float *tex_make_noise(int size, vec3 base, float amount, uint32_t seed) {
  float *t = ts_xmalloc((size_t)size * size * 3 * sizeof(float));
  ts_rng rng; ts_rng_seed(&rng, seed);
  for (int i = 0; i < size * size; i++) {
    float n = 1.0f + (ts_rng_float(&rng) - 0.5f) * 2.0f * amount;
    t[i * 3 + 0] = base.x * n; t[i * 3 + 1] = base.y * n; t[i * 3 + 2] = base.z * n;
  }
  return t;
}

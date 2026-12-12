/* sw_renderer.c - Software-Renderer (Referenz-Backend)
 *
 * Pipeline pro Frame:
 *   Mesh-Tabelle -> Szene/Animation (Pfade) -> Vertex-Shader -> Clipping (6 Ebenen,
 *   homogen) -> Viewport-Transformation -> Backface-Culling -> Rasterizer mit
 *   Pixel-Shader (perspektivisch korrekt, Mip-Mapping) -> Post-Processing
 *   (Auto-Exposure, Tone-Mapping, sRGB, Dithering auf waehlbare Bittiefe).
 *
 * Framebuffer ist float-RGB (HDR, linear). Ausgabe: SDL_Texture (ARGB8888).
 */
#include <SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <float.h>
#include "render/render.h"
#include "core/util.h"
#include "render/font.h"
#include "core/threadpool.h"

/* ====================================================================== */
/* Datentypen                                                             */
/* ====================================================================== */

typedef struct { float *rgb; int w, h; } tex_level;
#define MAX_MIPS 14
typedef struct {
  int valid;
  int nlevels;
  tex_level lv[MAX_MIPS];
} tex_t;

typedef struct {
  int valid;
  ts_vertex *verts; uint32_t nverts;
  uint32_t *idx;    uint32_t nidx;
  vec3 bmin, bmax;   /* Objekt-AABB fuer Instanz-Culling */
} mesh_t;

/* Vertex nach dem Vertex-Shader (alles floats hintereinander -> lerp-bar) */
typedef struct {
  vec4 clip;
  vec3 wpos, wn, vn;
  vec2 uv;
  vec3 col;
  /* nach Viewport-Transformation: */
} vtx;
#define VTX_NF 18
_Static_assert(sizeof(vtx) == VTX_NF * sizeof(float), "vtx layout");

typedef struct { float sx, sy, z, iw; } scr_t;   /* Screen-Daten parallel zu vtx */

struct ts_renderer {
  SDL_Window *win;
  SDL_Renderer *sdl;
  SDL_Texture *sdl_tex;
  int W, H;
  float *fb;       /* W*H*3 HDR */
  float *depth;    /* W*H, NDC z */
  uint32_t *out;   /* W*H ARGB */
  float *err;      /* Fehlerpuffer fuer Dithering (je Band 2 Zeilen) */

  mesh_t *meshes; int nmeshes, capmeshes;
  tex_t *texs;    int ntexs, captexs;

  /* Geometrie-Arena (Vertex-Shader-Ausgabe aller Instanzen des Frames) + Dreiecksliste fuer den parallelen Rasterizer */
  vtx *ar_v; scr_t *ar_s; size_t ar_n, ar_cap;
  struct tri_s *tris; size_t ntris, captris;
  struct draw_ctx_s *ctxs; int nctx, capctx;
  uint32_t *bin_idx; size_t cap_bin; uint32_t *bin_start; int cap_bands;

  ts_pool *pool; int nthreads_req;
  float *sm; int smS;          /* Schattenkarte: max. Licht-Tiefe je Texel */
  struct stri_s *stris; size_t nstris, capstris; uint32_t *sbin_idx; size_t cap_sbin; uint32_t sbin_start[258];

  float exposure; int exposure_init;
  int st_in, st_drawn;
};

typedef struct draw_ctx_s {
  ts_renderer *r;
  int W, H;
  ts_view_mode mode;
  const ts_render_settings *set;
  vec3 ldir, lcol, lamb;
  int double_sided, unlit;
  vec3 tint;
  const tex_t *tex;
  int ortho; float oa, ob;      /* ortho: dist = -(z - ob)/oa */
  int blend; float alpha;       /* Alpha-Blending (Partikel) */
  float fog_density; vec3 fog_col;
  int shadow; vec3 sc, slr, slu, sld; float sR, sk; int sS; const float *sm;   /* Schattenkarte */
} draw_ctx;

typedef struct tri_s { uint32_t i[3]; uint32_t ctx; int32_t miny, maxy; int back; } tri_t;
#define BAND_H 16
#define MAX_BANDS 32

/* ====================================================================== */
/* Texturen                                                               */
/* ====================================================================== */

static void tex_build_mips(tex_t *t, const float *rgb, int w, int h) {
  t->nlevels = 0;
  t->lv[0].w = w; t->lv[0].h = h;
  t->lv[0].rgb = ts_xmalloc((size_t)w * h * 3 * sizeof(float));
  memcpy(t->lv[0].rgb, rgb, (size_t)w * h * 3 * sizeof(float));
  t->nlevels = 1;
  while (t->nlevels < MAX_MIPS) {
    tex_level *p = &t->lv[t->nlevels - 1];
    if (p->w == 1 && p->h == 1) break;
    int nw = p->w > 1 ? p->w / 2 : 1, nh = p->h > 1 ? p->h / 2 : 1;
    tex_level *n = &t->lv[t->nlevels];
    n->w = nw; n->h = nh;
    n->rgb = ts_xmalloc((size_t)nw * nh * 3 * sizeof(float));
    for (int y = 0; y < nh; y++)
      for (int x = 0; x < nw; x++) {
        int x0 = x * 2, y0 = y * 2;
        int x1 = x0 + 1 < p->w ? x0 + 1 : x0, y1 = y0 + 1 < p->h ? y0 + 1 : y0;
        for (int c = 0; c < 3; c++)
          n->rgb[(y * nw + x) * 3 + c] = 0.25f * (p->rgb[(y0 * p->w + x0) * 3 + c] + p->rgb[(y0 * p->w + x1) * 3 + c] +
                                                 p->rgb[(y1 * p->w + x0) * 3 + c] + p->rgb[(y1 * p->w + x1) * 3 + c]);
      }
    t->nlevels++;
  }
}

static inline int wrapi(int v, int n) { v %= n; return v < 0 ? v + n : v; }

static void tex_sample(const tex_t *t, int lvl, float u, float v, float *o) {
  const tex_level *L = &t->lv[lvl];
  float fx = u * L->w - 0.5f, fy = v * L->h - 0.5f;
  float flx = floorf(fx), fly = floorf(fy);
  int x0 = (int)flx, y0 = (int)fly;
  float ax = fx - flx, ay = fy - fly;
  int xa = wrapi(x0, L->w), xb = wrapi(x0 + 1, L->w), ya = wrapi(y0, L->h), yb = wrapi(y0 + 1, L->h);
  const float *p00 = &L->rgb[(ya * L->w + xa) * 3], *p10 = &L->rgb[(ya * L->w + xb) * 3];
  const float *p01 = &L->rgb[(yb * L->w + xa) * 3], *p11 = &L->rgb[(yb * L->w + xb) * 3];
  for (int c = 0; c < 3; c++) {
    float top = p00[c] + (p10[c] - p00[c]) * ax;
    float bot = p01[c] + (p11[c] - p01[c]) * ax;
    o[c] = top + (bot - top) * ay;
  }
}

/* ====================================================================== */
/* Vertex-Shader                                                          */
/* ====================================================================== */

typedef struct { mat4 mvp, model, nmat_w, nmat_v; } vs_uniforms;

static inline void vertex_shader(const ts_vertex *in, const vs_uniforms *u, vtx *out) {
  out->clip = m4_mul_v4(u->mvp, v4_from3(in->pos, 1.0f));
  out->wpos = m4_point(u->model, in->pos);
  out->wn = m4_dir(u->nmat_w, in->normal);
  out->vn = m4_dir(u->nmat_v, in->normal);
  out->uv = in->uv;
  out->col = in->color;
}

/* ====================================================================== */
/* Clipping                                                               */
/* ====================================================================== */

static inline float plane_dist(const vec4 *c, int k) {
  switch (k) {
    case 0: return c->w + c->x;
    case 1: return c->w - c->x;
    case 2: return c->w + c->y;
    case 3: return c->w - c->y;
    case 4: return c->w + c->z;
    default: return c->w - c->z;
  }
}
static inline int outcode(const vec4 *c) {
  int o = 0;
  for (int k = 0; k < 6; k++) if (plane_dist(c, k) < 0) o |= 1 << k;
  return o;
}
static inline vtx vtx_lerp(const vtx *a, const vtx *b, float t) {
  vtx r; const float *fa = (const float *)a, *fb = (const float *)b; float *fr = (float *)&r;
  for (int i = 0; i < VTX_NF; i++) fr[i] = fa[i] + (fb[i] - fa[i]) * t;
  return r;
}
/* Sutherland-Hodgman gegen alle 6 Frustum-Ebenen. poly Kapazitaet >= 16. */
static int clip_polygon(vtx *poly, int n) {
  vtx tmp[16];
  for (int k = 0; k < 6; k++) {
    int m = 0;
    for (int i = 0; i < n; i++) {
      const vtx *a = &poly[i], *b = &poly[(i + 1) % n];
      float da = plane_dist(&a->clip, k), db = plane_dist(&b->clip, k);
      if (da >= 0) tmp[m++] = *a;
      if ((da >= 0) != (db >= 0)) tmp[m++] = vtx_lerp(a, b, da / (da - db));
      if (m > 14) break;
    }
    if (m < 3) return 0;
    memcpy(poly, tmp, (size_t)m * sizeof(vtx));
    n = m;
  }
  return n;
}

/* ====================================================================== */
/* Rasterizer + Pixel-Shader                                              */
/* ====================================================================== */

/* Schattenfaktor 0 (im Schatten) .. 1 (beleuchtet): bilineare 2x2-PCF auf der Schattenkarte */
static inline float shadow_factor(const draw_ctx *c, float wx, float wy, float wz) {
  float dx = wx - c->sc.x, dy = wy - c->sc.y, dz = wz - c->sc.z;
  float lx = dx * c->slr.x + dy * c->slr.y + dz * c->slr.z;
  float ly = dx * c->slu.x + dy * c->slu.y + dz * c->slu.z;
  float ld = dx * c->sld.x + dy * c->sld.y + dz * c->sld.z;
  float m = fmaxf(fabsf(lx), fabsf(ly)) / c->sR;
  if (m >= 1.0f) return 1.0f;
  float fx = (lx + c->sR) * c->sk - 0.5f, fy = (ly + c->sR) * c->sk - 0.5f;
  int ix = (int)floorf(fx), iy = (int)floorf(fy);
  float ax = fx - ix, ay = fy - iy;
  int S = c->sS;
  float acc = 0;
  for (int j = 0; j < 2; j++) for (int i = 0; i < 2; i++) {
    int x = ix + i, y = iy + j;
    if (x < 0 || y < 0 || x >= S || y >= S) { acc += (i ? ax : 1 - ax) * (j ? ay : 1 - ay); continue; }
    float lit = (ld >= c->sm[(size_t)y * S + x] - 0.05f) ? 1.0f : 0.0f;
    acc += lit * (i ? ax : 1 - ax) * (j ? ay : 1 - ay);
  }
  float fade = ts_clampf((m - 0.8f) / 0.2f, 0.0f, 1.0f);       /* weicher Rand der Schattenkarte */
  return acc + (1.0f - acc) * fade;
}

static void raster_tri(const draw_ctx *c, const vtx *v0, const vtx *v1, const vtx *v2,
                       const scr_t *s0, const scr_t *s1, const scr_t *s2, int back, int ylo, int yhi) {
  ts_renderer *r = c->r;
  float x0 = s0->sx, y0 = s0->sy, x1 = s1->sx, y1 = s1->sy, x2 = s2->sx, y2 = s2->sy;
  float det = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
  if (fabsf(det) < 1e-9f) return;
  float idet = 1.0f / det;

  int minx = (int)floorf(ts_minf(x0, ts_minf(x1, x2)));
  int maxx = (int)ceilf(ts_maxf(x0, ts_maxf(x1, x2)));
  int miny = (int)floorf(ts_minf(y0, ts_minf(y1, y2)));
  int maxy = (int)ceilf(ts_maxf(y0, ts_maxf(y1, y2)));
  if (minx < 0) minx = 0;
  if (miny < ylo) miny = ylo;
  if (maxx > c->W - 1) maxx = c->W - 1;
  if (maxy > yhi - 1) maxy = yhi - 1;
  if (minx > maxx || miny > maxy) return;

  float dl1dx = (y2 - y0) * idet, dl1dy = -(x2 - x0) * idet;
  float dl2dx = -(y1 - y0) * idet, dl2dy = (x1 - x0) * idet;
  float dl0dx = -dl1dx - dl2dx, dl0dy = -dl1dy - dl2dy;

  float px = minx + 0.5f, py = miny + 0.5f;
  float l1row = ((px - x0) * (y2 - y0) - (py - y0) * (x2 - x0)) * idet;
  float l2row = ((py - y0) * (x1 - x0) - (px - x0) * (y1 - y0)) * idet;
  float l0row = 1.0f - l1row - l2row;

  float iw0 = s0->iw, iw1 = s1->iw, iw2 = s2->iw;
  float z0 = s0->z, z1 = s1->z, z2 = s2->z;

  /* fuer LOD: Gradienten von u/w, v/w, 1/w */
  int do_tex = (c->mode == TS_VIEW_TEXTURED && c->tex != NULL);
  float uw0 = v0->uv.x * iw0, uw1 = v1->uv.x * iw1, uw2 = v2->uv.x * iw2;
  float vw0 = v0->uv.y * iw0, vw1 = v1->uv.y * iw1, vw2 = v2->uv.y * iw2;
  float dUwdx = uw0 * dl0dx + uw1 * dl1dx + uw2 * dl2dx, dUwdy = uw0 * dl0dy + uw1 * dl1dy + uw2 * dl2dy;
  float dVwdx = vw0 * dl0dx + vw1 * dl1dx + vw2 * dl2dx, dVwdy = vw0 * dl0dy + vw1 * dl1dy + vw2 * dl2dy;
  float dIdx = iw0 * dl0dx + iw1 * dl1dx + iw2 * dl2dx, dIdy = iw0 * dl0dy + iw1 * dl1dy + iw2 * dl2dy;
  float tw = 1, th = 1;
  if (do_tex) { tw = (float)c->tex->lv[0].w; th = (float)c->tex->lv[0].h; }

  const float EPS = -1e-5f;
  float bsign = back ? -1.0f : 1.0f;

  for (int y = miny; y <= maxy; y++) {
    float l0 = l0row, l1 = l1row, l2 = l2row;
    size_t rowi = (size_t)y * c->W;
    for (int x = minx; x <= maxx; x++, l0 += dl0dx, l1 += dl1dx, l2 += dl2dx) {
      if (l0 < EPS || l1 < EPS || l2 < EPS) continue;
      float z = l0 * z0 + l1 * z1 + l2 * z2;
      size_t idx = rowi + x;
      if (z >= r->depth[idx] || z < -1.0f) continue;

      float p0 = l0 * iw0, p1 = l1 * iw1, p2 = l2 * iw2;
      float iw = p0 + p1 + p2;
      if (iw <= 0) continue;
      float inv = 1.0f / iw;
      float q0 = p0 * inv, q1 = p1 * inv, q2 = p2 * inv;
      float col[3];

      switch (c->mode) {
      case TS_VIEW_TEXTURED: {
        float albedo[3] = {1, 1, 1};
        float texr = 1.0f;
        if (do_tex) {
          float u = (l0 * uw0 + l1 * uw1 + l2 * uw2) * inv;
          float v = (l0 * vw0 + l1 * vw1 + l2 * vw2) * inv;
          float dudx = (dUwdx - u * dIdx) * inv, dudy = (dUwdy - u * dIdy) * inv;
          float dvdx = (dVwdx - v * dIdx) * inv, dvdy = (dVwdy - v * dIdy) * inv;
          float rx = hypotf(dudx * tw, dvdx * th), ry = hypotf(dudy * tw, dvdy * th);
          float rho = rx > ry ? rx : ry;
          int lod = rho > 1.0f ? (int)(log2f(rho) + 0.5f) : 0;
          if (lod >= c->tex->nlevels) lod = c->tex->nlevels - 1;
          tex_sample(c->tex, lod, u, v, albedo);
          texr = albedo[0];
        }
        float cr = (q0 * v0->col.x + q1 * v1->col.x + q2 * v2->col.x) * c->tint.x;
        float cg = (q0 * v0->col.y + q1 * v1->col.y + q2 * v2->col.y) * c->tint.y;
        float cb = (q0 * v0->col.z + q1 * v1->col.z + q2 * v2->col.z) * c->tint.z;
        albedo[0] *= cr; albedo[1] *= cg; albedo[2] *= cb;
        if (c->unlit) { col[0] = albedo[0]; col[1] = albedo[1]; col[2] = albedo[2]; }
        else {
          vec3 n = v3(q0 * v0->wn.x + q1 * v1->wn.x + q2 * v2->wn.x,
                      q0 * v0->wn.y + q1 * v1->wn.y + q2 * v2->wn.y,
                      q0 * v0->wn.z + q1 * v1->wn.z + q2 * v2->wn.z);
          n = v3_scale(v3_norm(n), bsign);
          float d = v3_dot(n, c->ldir); if (d < 0) d = 0;
          if (c->shadow && d > 0.0f) {
            float off = 0.06f + 0.12f * (1.0f - d);       /* Normal-Offset gegen Akne */
            float wx = q0 * v0->wpos.x + q1 * v1->wpos.x + q2 * v2->wpos.x + n.x * off;
            float wy = q0 * v0->wpos.y + q1 * v1->wpos.y + q2 * v2->wpos.y + n.y * off;
            float wz = q0 * v0->wpos.z + q1 * v1->wpos.z + q2 * v2->wpos.z + n.z * off;
            d *= shadow_factor(c, wx, wy, wz);
          }
          col[0] = albedo[0] * (c->lamb.x + c->lcol.x * d);
          col[1] = albedo[1] * (c->lamb.y + c->lcol.y * d);
          col[2] = albedo[2] * (c->lamb.z + c->lcol.z * d);
        }
        if (c->fog_density > 0.0f && !c->ortho) {      /* exponentieller Nebel (Tiefe = 1/iw) */
          float f = 1.0f - expf(-c->fog_density * inv);
          col[0] += (c->fog_col.x - col[0]) * f; col[1] += (c->fog_col.y - col[1]) * f; col[2] += (c->fog_col.z - col[2]) * f;
        }
        if (c->blend) {
          float a = c->alpha * texr;
          float *d = &r->fb[idx * 3];
          d[0] += (col[0] - d[0]) * a; d[1] += (col[1] - d[1]) * a; d[2] += (col[2] - d[2]) * a;
          continue;                                    /* kein Z-Schreiben */
        }
        break; }
      case TS_VIEW_ZBUFFER: {
        float val;
        if (c->set->zbuf_height_mode) {
          float wy = q0 * v0->wpos.y + q1 * v1->wpos.y + q2 * v2->wpos.y;
          val = (wy - c->set->zbuf_min_h) / (c->set->zbuf_max_h - c->set->zbuf_min_h);
        } else {
          float dist = c->ortho ? -(z - c->ob) / c->oa : inv;
          val = 1.0f - (dist - c->set->zbuf_near_far[0]) / (c->set->zbuf_near_far[1] - c->set->zbuf_near_far[0]);
        }
        val = ts_clampf(val, 0.0f, 1.0f);
        col[0] = col[1] = col[2] = val;
        break; }
      case TS_VIEW_NORMALS_VIEW: {
        vec3 n = v3(q0 * v0->vn.x + q1 * v1->vn.x + q2 * v2->vn.x,
                    q0 * v0->vn.y + q1 * v1->vn.y + q2 * v2->vn.y,
                    q0 * v0->vn.z + q1 * v1->vn.z + q2 * v2->vn.z);
        n = v3_scale(v3_norm(n), bsign);
        col[0] = n.x * 0.5f + 0.5f; col[1] = n.y * 0.5f + 0.5f; col[2] = n.z * 0.5f + 0.5f;
        break; }
      case TS_VIEW_NORMALS_WORLD: {
        vec3 n = v3(q0 * v0->wn.x + q1 * v1->wn.x + q2 * v2->wn.x,
                    q0 * v0->wn.y + q1 * v1->wn.y + q2 * v2->wn.y,
                    q0 * v0->wn.z + q1 * v1->wn.z + q2 * v2->wn.z);
        n = v3_scale(v3_norm(n), bsign);
        col[0] = n.x * 0.5f + 0.5f; col[1] = n.y * 0.5f + 0.5f; col[2] = n.z * 0.5f + 0.5f;
        break; }
      default:
        col[0] = col[1] = col[2] = 1.0f;
      }
      r->depth[idx] = z;
      float *dst = &r->fb[idx * 3];
      dst[0] = col[0]; dst[1] = col[1]; dst[2] = col[2];
    }
    l0row += dl0dy; l1row += dl1dy; l2row += dl2dy;
  }
}

static void draw_line(const draw_ctx *c, const scr_t *a, const scr_t *b) {
  ts_renderer *r = c->r;
  float dx = b->sx - a->sx, dy = b->sy - a->sy;
  float m = fabsf(dx) > fabsf(dy) ? fabsf(dx) : fabsf(dy);
  int steps = (int)ceilf(m); if (steps < 1) steps = 1;
  for (int i = 0; i <= steps; i++) {
    float t = (float)i / steps;
    int ix = (int)(a->sx + dx * t), iy = (int)(a->sy + dy * t);
    if (ix < 0 || iy < 0 || ix >= c->W || iy >= c->H) continue;
    float z = a->z + (b->z - a->z) * t - 1e-4f;
    size_t idx = (size_t)iy * c->W + ix;
    if (z >= r->depth[idx]) continue;
    float iw = a->iw + (b->iw - a->iw) * t;
    float dist = iw > 1e-9f ? 1.0f / iw : 1000.0f;
    float br = 0.25f + 0.75f / (1.0f + dist * 0.03f);
    r->depth[idx] = z;
    r->fb[idx * 3 + 0] = 0.55f * br; r->fb[idx * 3 + 1] = 1.0f * br; r->fb[idx * 3 + 2] = 0.65f * br;
  }
}

/* ====================================================================== */
/* Schattenkarte (orthographisch aus Lichtrichtung, Tiefe = Abstand zur Lichtebene) */
/* ====================================================================== */

static size_t arena_alloc(ts_renderer *r, size_t n);
typedef struct stri_s { float x[3], y[3], z[3]; int miny, maxy; } stri_t;
typedef struct { ts_renderer *r; int S, nb; } sm_job;

static void sm_raster_band(void *ud, int job, int worker) {
  (void)worker;
  sm_job *sj = (sm_job *)ud; ts_renderer *r = sj->r; int S = sj->S;
  int y0 = job * BAND_H, y1 = y0 + BAND_H; if (y1 > S) y1 = S;
  for (size_t i = (size_t)y0 * S; i < (size_t)y1 * S; i++) r->sm[i] = -1e9f;
  for (uint32_t k = r->sbin_start[job]; k < r->sbin_start[job + 1]; k++) {
    const stri_t *t = &r->stris[r->sbin_idx[k]];
    float det = (t->x[1] - t->x[0]) * (t->y[2] - t->y[0]) - (t->x[2] - t->x[0]) * (t->y[1] - t->y[0]);
    if (fabsf(det) < 1e-9f) continue;
    float idet = 1.0f / det;
    int minx = (int)floorf(fminf(t->x[0], fminf(t->x[1], t->x[2])));
    int maxx = (int)ceilf(fmaxf(t->x[0], fmaxf(t->x[1], t->x[2])));
    if (minx < 0) minx = 0;
    if (maxx > S - 1) maxx = S - 1;
    int miny = t->miny < y0 ? y0 : t->miny, maxy = t->maxy > y1 - 1 ? y1 - 1 : t->maxy;
    for (int y = miny; y <= maxy; y++) {
      float py = y + 0.5f;
      for (int x = minx; x <= maxx; x++) {
        float px = x + 0.5f;
        float l1 = ((px - t->x[0]) * (t->y[2] - t->y[0]) - (py - t->y[0]) * (t->x[2] - t->x[0])) * idet;
        float l2 = ((py - t->y[0]) * (t->x[1] - t->x[0]) - (px - t->x[0]) * (t->y[1] - t->y[0])) * idet;
        float l0 = 1.0f - l1 - l2;
        if (l0 < -1e-4f || l1 < -1e-4f || l2 < -1e-4f) continue;
        float z = l0 * t->z[0] + l1 * t->z[1] + l2 * t->z[2];
        float *dst = &r->sm[(size_t)y * S + x];
        if (z > *dst) *dst = z;
      }
    }
  }
}

/* Berechnet die Schattenkarte; fuellt die Schatten-Felder von *c. Rueckgabe 1 = aktiv. */
static int shadow_pass(ts_renderer *r, const ts_scene *scene, draw_ctx *c) {
  const int S = 1024;
  if (r->smS != S) { free(r->sm); r->sm = ts_xmalloc((size_t)S * S * sizeof(float)); r->smS = S; }
  float R = scene->shadow_radius;
  vec3 L = v3_norm(scene->light.dir);
  vec3 up = fabsf(L.y) > 0.95f ? v3(1, 0, 0) : v3(0, 1, 0);
  vec3 Lr = v3_norm(v3_cross(up, L)), Lu = v3_cross(L, Lr);
  float k = S / (2.0f * R), texel = 1.0f / k;
  /* Mittelpunkt auf das Texelraster einrasten (kein Flimmern beim Fahren) */
  vec3 cen = scene->shadow_center;
  float cx = floorf(v3_dot(cen, Lr) / texel) * texel, cy = floorf(v3_dot(cen, Lu) / texel) * texel, cz = v3_dot(cen, L);
  cen = v3_add(v3_add(v3_scale(Lr, cx), v3_scale(Lu, cy)), v3_scale(L, cz));
  r->nstris = 0;
  for (int ii = 0; ii < scene->ninstances; ii++) {
    const ts_instance *in = &scene->instances[ii];
    if (!(in->flags & TS_INST_VISIBLE) || (in->flags & (TS_INST_UNLIT | TS_INST_BLEND | TS_INST_NO_SHADOW))) continue;
    if (in->mesh < 0 || in->mesh >= r->nmeshes || !r->meshes[in->mesh].valid) continue;
    const mesh_t *m = &r->meshes[in->mesh];
    mat4 model = in->transform;
    if (in->path) model = m4_mul(ts_path_eval(in->path, scene->time + in->time_offset), model);
    /* AABB in Lichtraum gegen die Karte */
    float bx0 = 1e9f, bx1 = -1e9f, by0 = 1e9f, by1 = -1e9f;
    for (int q = 0; q < 8; q++) {
      vec3 cr = v3((q & 1) ? m->bmax.x : m->bmin.x, (q & 2) ? m->bmax.y : m->bmin.y, (q & 4) ? m->bmax.z : m->bmin.z);
      vec3 d = v3_sub(m4_point(model, cr), cen);
      float lx = v3_dot(d, Lr), ly = v3_dot(d, Lu);
      bx0 = fminf(bx0, lx); bx1 = fmaxf(bx1, lx); by0 = fminf(by0, ly); by1 = fmaxf(by1, ly);
    }
    if (bx1 < -R || bx0 > R || by1 < -R || by0 > R) continue;
    size_t base = arena_alloc(r, m->nverts);     /* Arena als Zwischenspeicher fuer Licht-Koordinaten (x,y in clip.x/.y, z in clip.z) */
    for (uint32_t v = 0; v < m->nverts; v++) {
      vec3 d = v3_sub(m4_point(model, m->verts[v].pos), cen);
      vtx *o = &r->ar_v[base + v];
      o->clip.x = (v3_dot(d, Lr) + R) * k; o->clip.y = (v3_dot(d, Lu) + R) * k; o->clip.z = v3_dot(d, L);
    }
    for (uint32_t t = 0; t + 2 < m->nidx; t += 3) {
      uint32_t i0 = m->idx[t], i1 = m->idx[t + 1], i2 = m->idx[t + 2];
      if (i0 >= m->nverts || i1 >= m->nverts || i2 >= m->nverts) continue;
      const vtx *a = &r->ar_v[base + i0], *b = &r->ar_v[base + i1], *d = &r->ar_v[base + i2];
      float miny = fminf(a->clip.y, fminf(b->clip.y, d->clip.y)), maxy = fmaxf(a->clip.y, fmaxf(b->clip.y, d->clip.y));
      float minx = fminf(a->clip.x, fminf(b->clip.x, d->clip.x)), maxx = fmaxf(a->clip.x, fmaxf(b->clip.x, d->clip.x));
      if (maxy < 0 || miny >= S || maxx < 0 || minx >= S) continue;
      if (r->nstris == r->capstris) { r->capstris = r->capstris ? r->capstris * 2 : 16384; r->stris = ts_xrealloc(r->stris, r->capstris * sizeof(stri_t)); }
      stri_t *o = &r->stris[r->nstris++];
      o->x[0] = a->clip.x; o->y[0] = a->clip.y; o->z[0] = a->clip.z;
      o->x[1] = b->clip.x; o->y[1] = b->clip.y; o->z[1] = b->clip.z;
      o->x[2] = d->clip.x; o->y[2] = d->clip.y; o->z[2] = d->clip.z;
      o->miny = (int)floorf(fmaxf(miny, 0)); o->maxy = (int)ceilf(fminf(maxy, (float)S - 1));
    }
    r->ar_n = base;                              /* Arena wieder freigeben */
  }
  /* nach Zeilenbaendern einsortieren */
  const int nb = S / BAND_H;
  memset(r->sbin_start, 0, sizeof r->sbin_start);
  size_t total = 0;
  for (size_t i = 0; i < r->nstris; i++) { int b0 = r->stris[i].miny / BAND_H, b1 = r->stris[i].maxy / BAND_H; for (int b = b0; b <= b1; b++) r->sbin_start[b + 1]++; total += (size_t)(b1 - b0 + 1); }
  for (int b = 0; b < nb; b++) r->sbin_start[b + 1] += r->sbin_start[b];
  if (total > r->cap_sbin) { r->cap_sbin = total * 2 + 1024; r->sbin_idx = ts_xrealloc(r->sbin_idx, r->cap_sbin * sizeof(uint32_t)); }
  uint32_t fill[258];
  for (int b = 0; b < nb; b++) fill[b] = r->sbin_start[b];
  for (size_t i = 0; i < r->nstris; i++) { int b0 = r->stris[i].miny / BAND_H, b1 = r->stris[i].maxy / BAND_H; for (int b = b0; b <= b1; b++) r->sbin_idx[fill[b]++] = (uint32_t)i; }
  sm_job sj = {r, S, nb};
  ts_pool_run(r->pool, nb, sm_raster_band, &sj);

  c->shadow = 1; c->sc = cen; c->slr = Lr; c->slu = Lu; c->sld = L; c->sR = R; c->sk = k; c->sS = S; c->sm = r->sm;
  return 1;
}

/* Arena: Platz fuer n weitere Vertices (Index des ersten zurueckgeben) */
static size_t arena_alloc(ts_renderer *r, size_t n) {
  if (r->ar_n + n > r->ar_cap) {
    r->ar_cap = (r->ar_n + n) * 2 + 4096;
    r->ar_v = ts_xrealloc(r->ar_v, r->ar_cap * sizeof(vtx));
    r->ar_s = ts_xrealloc(r->ar_s, r->ar_cap * sizeof(scr_t));
  }
  size_t base = r->ar_n; r->ar_n += n;
  return base;
}
static inline void to_screen(const draw_ctx *c, const vtx *v, scr_t *s) {
  if (v->clip.w <= 1e-9f) { s->sx = s->sy = s->z = s->iw = 0; return; }
  float iw = 1.0f / v->clip.w;
  float nx = v->clip.x * iw, ny = v->clip.y * iw, nz = v->clip.z * iw;
  s->sx = (nx * 0.5f + 0.5f) * c->W;
  s->sy = (1.0f - (ny * 0.5f + 0.5f)) * c->H;
  s->z = nz; s->iw = iw;
}

/* Dreieck aus Arena-Vertices: Culling, danach in die Dreiecksliste (oder bei Wireframe sofort zeichnen). */
static void emit_tri(const draw_ctx *c, int ctx_index, uint32_t a, uint32_t b, uint32_t d, int *drawn) {
  ts_renderer *r = c->r;
  const scr_t *s0 = &r->ar_s[a], *s1 = &r->ar_s[b], *s2 = &r->ar_s[d];
  float area = 0.5f * ((s1->sx - s0->sx) * (s2->sy - s0->sy) - (s2->sx - s0->sx) * (s1->sy - s0->sy));
  if (fabsf(area) < 1e-8f) return;
  int back = area > 0;
  if (back && !c->double_sided) return;
  (*drawn)++;
  if (c->mode == TS_VIEW_WIREFRAME) {
    draw_line(c, s0, s1); draw_line(c, s1, s2); draw_line(c, s2, s0);
    return;
  }
  int miny = (int)floorf(ts_minf(s0->sy, ts_minf(s1->sy, s2->sy)));
  int maxy = (int)ceilf(ts_maxf(s0->sy, ts_maxf(s1->sy, s2->sy)));
  if (miny < 0) miny = 0;
  if (maxy > c->H - 1) maxy = c->H - 1;
  if (miny > maxy) return;
  if (r->ntris == r->captris) { r->captris = r->captris ? r->captris * 2 : 65536; r->tris = ts_xrealloc(r->tris, r->captris * sizeof(tri_t)); }
  tri_t *t = &r->tris[r->ntris++];
  t->i[0] = a; t->i[1] = b; t->i[2] = d; t->ctx = (uint32_t)ctx_index; t->miny = miny; t->maxy = maxy; t->back = back;
}

/* Geclipptes Polygon: Vertices in die Arena, als Faecher triangulieren */
static void emit_polygon(const draw_ctx *c, int ctx_index, const vtx *p, int n, int *drawn) {
  ts_renderer *r = c->r;
  size_t base = arena_alloc(r, (size_t)n);
  for (int i = 0; i < n; i++) { r->ar_v[base + i] = p[i]; to_screen(c, &p[i], &r->ar_s[base + i]); }
  if (c->mode == TS_VIEW_WIREFRAME) {       /* Umriss des Polygons, nicht die Faecher-Diagonalen */
    int cnt = 0; float area = 0;
    for (int i = 0; i < n; i++) { int j = (i + 1) % n; area += r->ar_s[base + i].sx * r->ar_s[base + j].sy - r->ar_s[base + j].sx * r->ar_s[base + i].sy; }
    if (fabsf(area) < 1e-8f || (area > 0 && !c->double_sided)) return;
    (void)cnt; (*drawn)++;
    for (int i = 0; i < n; i++) draw_line(c, &r->ar_s[base + i], &r->ar_s[base + (i + 1) % n]);
    return;
  }
  for (int i = 1; i + 1 < n; i++) emit_tri(c, ctx_index, (uint32_t)base, (uint32_t)(base + i), (uint32_t)(base + i + 1), drawn);
}

/* ---------- Paralleler Rasterizer: Zeilenbaender ---------- */

typedef struct { ts_renderer *r; float bg[3]; int clear; int nb; } band_job;

static void raster_band(void *ud, int job, int worker) {
  (void)worker;
  band_job *bj = (band_job *)ud; ts_renderer *r = bj->r;
  int y0 = job * BAND_H, y1 = y0 + BAND_H; if (y1 > r->H) y1 = r->H;
  if (bj->clear) {
    for (size_t i = (size_t)y0 * r->W; i < (size_t)y1 * r->W; i++) {
      r->fb[i * 3] = bj->bg[0]; r->fb[i * 3 + 1] = bj->bg[1]; r->fb[i * 3 + 2] = bj->bg[2]; r->depth[i] = 2.0f;
    }
  }
  for (uint32_t k = r->bin_start[job]; k < r->bin_start[job + 1]; k++) {
    const tri_t *t = &r->tris[r->bin_idx[k]];
    raster_tri(&r->ctxs[t->ctx], &r->ar_v[t->i[0]], &r->ar_v[t->i[1]], &r->ar_v[t->i[2]],
               &r->ar_s[t->i[0]], &r->ar_s[t->i[1]], &r->ar_s[t->i[2]], t->back, y0, y1);
  }
}

/* Dreiecke nach Baendern sortieren (stabil -> Zeichenreihenfolge pro Band bleibt erhalten) */
static void bin_tris(ts_renderer *r, int nb) {
  if (nb + 1 > r->cap_bands) { r->cap_bands = nb + 1; r->bin_start = ts_xrealloc(r->bin_start, (size_t)(nb + 1) * sizeof(uint32_t)); }
  memset(r->bin_start, 0, (size_t)(nb + 1) * sizeof(uint32_t));
  size_t total = 0;
  for (size_t i = 0; i < r->ntris; i++) {
    int b0 = r->tris[i].miny / BAND_H, b1 = r->tris[i].maxy / BAND_H;
    for (int b = b0; b <= b1; b++) r->bin_start[b + 1]++;
    total += (size_t)(b1 - b0 + 1);
  }
  for (int b = 0; b < nb; b++) r->bin_start[b + 1] += r->bin_start[b];
  if (total > r->cap_bin) { r->cap_bin = total * 2 + 1024; r->bin_idx = ts_xrealloc(r->bin_idx, r->cap_bin * sizeof(uint32_t)); }
  uint32_t fill[MAX_BANDS * 8];
  uint32_t *fp = nb <= (int)(sizeof fill / sizeof fill[0]) ? fill : ts_xmalloc((size_t)nb * sizeof(uint32_t));
  for (int b = 0; b < nb; b++) fp[b] = r->bin_start[b];
  for (size_t i = 0; i < r->ntris; i++) {
    int b0 = r->tris[i].miny / BAND_H, b1 = r->tris[i].maxy / BAND_H;
    for (int b = b0; b <= b1; b++) r->bin_idx[fp[b]++] = (uint32_t)i;
  }
  if (fp != fill) free(fp);
}

/* ====================================================================== */
/* Post-Processing                                                        */
/* ====================================================================== */

static float srgb_lut[4097];
static int srgb_lut_ready = 0;
static void build_srgb_lut(void) {
  for (int i = 0; i <= 4096; i++) {
    float x = (float)i / 4096.0f;
    srgb_lut[i] = x <= 0.0031308f ? 12.92f * x : 1.055f * powf(x, 1.0f / 2.4f) - 0.055f;
  }
  srgb_lut_ready = 1;
}
static inline float srgb_encode(float x) {
  x = ts_clampf(x, 0.0f, 1.0f);
  float f = x * 4096.0f; int i = (int)f; if (i >= 4096) return srgb_lut[4096];
  float a = f - i; return srgb_lut[i] + (srgb_lut[i + 1] - srgb_lut[i]) * a;
}
static inline float tonemap_ch(float x, int mode) {
  if (x < 0) x = 0;
  switch (mode) {
    case 0: return x > 1 ? 1 : x;
    case 1: return x / (1.0f + x);
    default: { float v = (x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f); return ts_clampf(v, 0.0f, 1.0f); }
  }
}

typedef struct { ts_renderer *r; const ts_render_settings *s; float ex; int hdr; int nb; } post_job;

/* Tonemap + sRGB + Dithering fuer Zeilen [y0,y1) (Fehlerdiffusion startet je Band neu) */
static void post_rows(void *ud, int job, int worker) {
  (void)worker;
  post_job *pj = (post_job *)ud; ts_renderer *r = pj->r; const ts_render_settings *s = pj->s;
  int W = r->W, H = r->H, hdr = pj->hdr; float ex = pj->ex;
  int y0 = (int)((long)H * job / pj->nb), y1 = (int)((long)H * (job + 1) / pj->nb);
  int bits = s->color_bits < 1 ? 1 : (s->color_bits > 8 ? 8 : s->color_bits);
  int levels = (1 << bits) - 1;
  float fl = (float)levels;
  size_t en = (size_t)(W + 2) * 3;
  float *ecur = r->err + (size_t)job * en * 2, *enext = ecur + en;
  memset(ecur, 0, en * sizeof(float));
  memset(enext, 0, en * sizeof(float));

  for (int y = y0; y < y1; y++) {
    int dir = (s->dither && (y & 1)) ? -1 : 1;     /* Serpentine */
    int x = dir > 0 ? 0 : W - 1;
    memset(enext, 0, en * sizeof(float));
    for (int n = 0; n < W; n++, x += dir) {
      const float *p = &r->fb[((size_t)y * W + x) * 3];
      float v[3];
      for (int ch = 0; ch < 3; ch++) {
        float lin = p[ch];
        if (hdr) v[ch] = srgb_encode(tonemap_ch(lin * ex, s->tonemap));
        else v[ch] = ts_clampf(lin, 0.0f, 1.0f);
      }
      int qi[3];
      for (int ch = 0; ch < 3; ch++) {
        float val = v[ch];
        float *ec = &ecur[(size_t)(x + 1) * 3 + ch];
        if (s->dither) val += *ec;
        int q = (int)floorf(val * fl + 0.5f);
        if (q < 0) q = 0; else if (q > levels) q = levels;
        qi[ch] = q;
        if (s->dither) {
          float e = val - (float)q / fl;
          /* Floyd-Steinberg (gespiegelt bei Gegenrichtung) */
          ecur[(size_t)(x + 1 + dir) * 3 + ch] += e * (7.0f / 16.0f);
          enext[(size_t)(x + 1 - dir) * 3 + ch] += e * (3.0f / 16.0f);
          enext[(size_t)(x + 1) * 3 + ch] += e * (5.0f / 16.0f);
          enext[(size_t)(x + 1 + dir) * 3 + ch] += e * (1.0f / 16.0f);
        }
      }
      uint32_t R = (uint32_t)(qi[0] * 255.0f / fl + 0.5f);
      uint32_t G = (uint32_t)(qi[1] * 255.0f / fl + 0.5f);
      uint32_t B = (uint32_t)(qi[2] * 255.0f / fl + 0.5f);
      r->out[(size_t)y * W + x] = 0xFF000000u | (R << 16) | (G << 8) | B;
    }
    float *tmp = ecur; ecur = enext; enext = tmp;
    memset(enext, 0, en * sizeof(float));
  }
}

static void post_process(ts_renderer *r, const ts_render_settings *s, float dt) {
  int W = r->W, H = r->H;
  int hdr = (s->view_mode == TS_VIEW_TEXTURED);

  /* --- Auto-Exposure (Eye Adaptation) --- */
  if (hdr) {
    if (s->auto_exposure) {
      double sum = 0; int cnt = 0;
      for (int y = 0; y < H; y += 4)
        for (int x = 0; x < W; x += 4) {
          const float *p = &r->fb[((size_t)y * W + x) * 3];
          float lum = 0.2126f * p[0] + 0.7152f * p[1] + 0.0722f * p[2];
          sum += logf(lum + 1e-4f); cnt++;
        }
      float avg = cnt ? expf((float)(sum / cnt)) : 0.18f;
      float wanted = ts_clampf(s->exposure_target / ts_maxf(avg, 1e-4f), 0.03f, 30.0f);
      if (!r->exposure_init) { r->exposure = wanted; r->exposure_init = 1; }
      else r->exposure += (wanted - r->exposure) * (1.0f - expf(-s->exposure_speed * dt));
    } else {
      r->exposure = s->exposure; r->exposure_init = 1;
    }
  }
  post_job pj = {r, s, hdr ? r->exposure : 1.0f, hdr, 1};
  int nt = ts_pool_size(r->pool);
  pj.nb = nt < MAX_BANDS ? nt : MAX_BANDS;
  if (pj.nb > H) pj.nb = H;
  ts_pool_run(r->pool, pj.nb, post_rows, &pj);
}

/* ====================================================================== */
/* UI-Overlay                                                             */
/* ====================================================================== */

static inline void ui_blend(ts_renderer *r, int x, int y, float cr, float cg, float cb, float a) {
  if (x < 0 || y < 0 || x >= r->W || y >= r->H) return;
  uint32_t *p = &r->out[(size_t)y * r->W + x];
  uint32_t d = *p;
  float dr = (float)((d >> 16) & 255), dg = (float)((d >> 8) & 255), db = (float)(d & 255);
  uint32_t R = (uint32_t)(dr + (cr * 255.0f - dr) * a + 0.5f);
  uint32_t G = (uint32_t)(dg + (cg * 255.0f - dg) * a + 0.5f);
  uint32_t B = (uint32_t)(db + (cb * 255.0f - db) * a + 0.5f);
  *p = 0xFF000000u | (R << 16) | (G << 8) | B;
}

static void ui_text(ts_renderer *r, const ts_ui_cmd *c, int ox, int oy, float cr, float cg, float cb, float a) {
  int sc = c->scale > 0 ? c->scale : 1;
  int x = (int)c->x + ox, y = (int)c->y + oy, cx = x;
  for (const char *s = c->text; s && *s; s++) {
    if (*s == '\n') { cx = x; y += TS_FONT_H * sc; continue; }
    int ch = (unsigned char)*s;
    if (ch < 32 || ch > 126) ch = '?';
    const unsigned char *g = ts_font[ch - 32];
    for (int row = 0; row < TS_FONT_H; row++)
      for (int col = 0; col < TS_FONT_W; col++)
        if (g[row] & (1 << (TS_FONT_W - 1 - col)))
          for (int dy = 0; dy < sc; dy++) for (int dx = 0; dx < sc; dx++)
            ui_blend(r, cx + col * sc + dx, y + row * sc + dy, cr, cg, cb, a);
    cx += (TS_FONT_W + 0) * sc;
  }
}

static void draw_ui(ts_renderer *r, const ts_ui_cmd *ui, int n) {
  for (int i = 0; i < n; i++) {
    const ts_ui_cmd *c = &ui[i];
    if (c->type == TS_UI_RECT) {
      int x0 = (int)c->x, y0 = (int)c->y, x1 = (int)(c->x + c->w), y1 = (int)(c->y + c->h);
      for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++) ui_blend(r, x, y, c->r, c->g, c->b, c->a);
    } else {
      int sc = c->scale > 0 ? c->scale : 1;
      ui_text(r, c, sc, sc, 0, 0, 0, c->a * 0.8f);    /* Schatten */
      ui_text(r, c, 0, 0, c->r, c->g, c->b, c->a);
    }
  }
}

/* ====================================================================== */
/* Backend-Funktionen                                                     */
/* ====================================================================== */

static void alloc_buffers(ts_renderer *r, int w, int h) {
  free(r->fb); free(r->depth); free(r->out); free(r->err);
  r->W = w; r->H = h;
  r->fb = ts_xmalloc((size_t)w * h * 3 * sizeof(float));
  r->depth = ts_xmalloc((size_t)w * h * sizeof(float));
  r->out = ts_xmalloc((size_t)w * h * sizeof(uint32_t));
  r->err = ts_xmalloc((size_t)(w + 2) * 3 * 2 * MAX_BANDS * sizeof(float));
  if (r->sdl_tex) SDL_DestroyTexture(r->sdl_tex);
  r->sdl_tex = SDL_CreateTexture(r->sdl, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, w, h);
  if (!r->sdl_tex) fprintf(stderr, "SDL_CreateTexture: %s\n", SDL_GetError());
}

static ts_renderer *sw_create(void *win, int w, int h) {
  if (!srgb_lut_ready) build_srgb_lut();
  ts_renderer *r = ts_xcalloc(1, sizeof *r);
  r->win = (SDL_Window *)win;
  SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0");
  r->sdl = SDL_CreateRenderer(r->win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
  if (!r->sdl) r->sdl = SDL_CreateRenderer(r->win, -1, SDL_RENDERER_ACCELERATED);
  if (!r->sdl) r->sdl = SDL_CreateRenderer(r->win, -1, SDL_RENDERER_SOFTWARE);
  if (!r->sdl) { fprintf(stderr, "SDL_CreateRenderer: %s\n", SDL_GetError()); free(r); return NULL; }
  alloc_buffers(r, w, h);
  return r;
}

static void sw_destroy(ts_renderer *r) {
  if (!r) return;
  for (int i = 0; i < r->nmeshes; i++) if (r->meshes[i].valid) { free(r->meshes[i].verts); free(r->meshes[i].idx); }
  for (int i = 0; i < r->ntexs; i++) if (r->texs[i].valid)
    for (int l = 0; l < r->texs[i].nlevels; l++) free(r->texs[i].lv[l].rgb);
  free(r->meshes); free(r->texs); free(r->ar_v); free(r->ar_s); free(r->tris); free(r->ctxs); free(r->bin_idx); free(r->bin_start);
  ts_pool_destroy(r->pool);
  free(r->fb); free(r->depth); free(r->out); free(r->err);
  if (r->sdl_tex) SDL_DestroyTexture(r->sdl_tex);
  if (r->sdl) SDL_DestroyRenderer(r->sdl);
  free(r);
}

static void sw_resize(ts_renderer *r, int w, int h) {
  if (w < 1) w = 1;
  if (h < 1) h = 1;
  if (w == r->W && h == r->H) return;
  alloc_buffers(r, w, h);
}

static ts_mesh_id sw_mesh_create(ts_renderer *r, const ts_mesh_desc *d) {
  int id = -1;
  for (int i = 0; i < r->nmeshes; i++) if (!r->meshes[i].valid) { id = i; break; }
  if (id < 0) {
    mesh_t z; memset(&z, 0, sizeof z);
    TS_ARR_PUSH(r->meshes, r->nmeshes, r->capmeshes, z);
    id = r->nmeshes - 1;
  }
  mesh_t *m = &r->meshes[id];
  m->valid = 1;
  m->nverts = d->nverts; m->nidx = d->nindices;
  m->verts = ts_xmalloc((size_t)d->nverts * sizeof(ts_vertex));
  memcpy(m->verts, d->verts, (size_t)d->nverts * sizeof(ts_vertex));
  m->idx = ts_xmalloc((size_t)d->nindices * sizeof(uint32_t));
  memcpy(m->idx, d->indices, (size_t)d->nindices * sizeof(uint32_t));
  m->bmin = v3(FLT_MAX, FLT_MAX, FLT_MAX); m->bmax = v3(-FLT_MAX, -FLT_MAX, -FLT_MAX);
  for (uint32_t i = 0; i < d->nverts; i++) {
    vec3 p = d->verts[i].pos;
    m->bmin = v3(ts_minf(m->bmin.x, p.x), ts_minf(m->bmin.y, p.y), ts_minf(m->bmin.z, p.z));
    m->bmax = v3(ts_maxf(m->bmax.x, p.x), ts_maxf(m->bmax.y, p.y), ts_maxf(m->bmax.z, p.z));
  }
  return id;
}
static void sw_mesh_destroy(ts_renderer *r, ts_mesh_id id) {
  if (id < 0 || id >= r->nmeshes || !r->meshes[id].valid) return;
  free(r->meshes[id].verts); free(r->meshes[id].idx);
  memset(&r->meshes[id], 0, sizeof(mesh_t));
}
static ts_tex_id sw_texture_create(ts_renderer *r, const ts_texture_desc *d) {
  int id = -1;
  for (int i = 0; i < r->ntexs; i++) if (!r->texs[i].valid) { id = i; break; }
  if (id < 0) {
    tex_t z; memset(&z, 0, sizeof z);
    TS_ARR_PUSH(r->texs, r->ntexs, r->captexs, z);
    id = r->ntexs - 1;
  }
  tex_t *t = &r->texs[id];
  memset(t, 0, sizeof *t);
  t->valid = 1;
  tex_build_mips(t, d->rgb, d->w, d->h);
  return id;
}
static void sw_texture_destroy(ts_renderer *r, ts_tex_id id) {
  if (id < 0 || id >= r->ntexs || !r->texs[id].valid) return;
  for (int l = 0; l < r->texs[id].nlevels; l++) free(r->texs[id].lv[l].rgb);
  memset(&r->texs[id], 0, sizeof(tex_t));
}

static void sw_stats(ts_renderer *r, int *tin, int *tdrawn, float *ex) {
  if (tin) *tin = r->st_in;
  if (tdrawn) *tdrawn = r->st_drawn;
  if (ex) *ex = r->exposure;
}

static void sw_render(ts_renderer *r, const ts_scene *scene, const ts_render_settings *s) {
  int W = r->W, H = r->H;
  size_t npix = (size_t)W * H;

  /* --- Thread-Pool (Anzahl aenderbar zur Laufzeit) --- */
  int want = s->threads <= 0 ? ts_pool_auto_threads() : (s->threads > 32 ? 32 : s->threads);
  if (!r->pool || r->nthreads_req != want) {
    ts_pool_destroy(r->pool);
    r->pool = ts_pool_create(want);
    r->nthreads_req = want;
  }

  /* --- Clear-Farbe --- */
  band_job bj; memset(&bj, 0, sizeof bj);
  bj.r = r;
  switch (s->view_mode) {
    case TS_VIEW_TEXTURED: bj.bg[0] = scene->light.sky_color.x; bj.bg[1] = scene->light.sky_color.y; bj.bg[2] = scene->light.sky_color.z; break;
    case TS_VIEW_WIREFRAME: bj.bg[0] = 0.01f; bj.bg[1] = 0.01f; bj.bg[2] = 0.02f; break;
    case TS_VIEW_ZBUFFER: bj.bg[0] = bj.bg[1] = bj.bg[2] = 0.0f; break;
    default: bj.bg[0] = bj.bg[1] = bj.bg[2] = 0.08f;
  }
  r->st_in = r->st_drawn = 0;
  r->ar_n = 0; r->ntris = 0; r->nctx = 0;
  const int nb = (H + BAND_H - 1) / BAND_H;
  bj.nb = nb;
  if (s->view_mode == TS_VIEW_WIREFRAME) {   /* Linien werden direkt gezeichnet -> seriell vorher loeschen */
    for (size_t i = 0; i < npix; i++) { r->fb[i * 3] = bj.bg[0]; r->fb[i * 3 + 1] = bj.bg[1]; r->fb[i * 3 + 2] = bj.bg[2]; r->depth[i] = 2.0f; }
    bj.clear = 0;
  } else bj.clear = 1;

  draw_ctx c;
  memset(&c, 0, sizeof c);
  c.r = r; c.W = W; c.H = H; c.mode = s->view_mode; c.set = s;
  c.ldir = v3_norm(scene->light.dir); c.lcol = scene->light.color; c.lamb = scene->light.ambient;
  const mat4 *P = &scene->camera.proj;
  c.ortho = (M4(*P, 3, 3) != 0.0f);
  c.oa = M4(*P, 2, 2); c.ob = M4(*P, 2, 3);
  c.fog_density = s->view_mode == TS_VIEW_TEXTURED ? scene->fog_density : 0.0f; c.fog_col = scene->fog_color;
  if (s->shadows && s->view_mode == TS_VIEW_TEXTURED && scene->shadow_radius > 1.0f && !c.ortho) shadow_pass(r, scene, &c);

  double tS = SDL_GetPerformanceCounter();
  /* ---- Phase A (seriell): Vertex-Shader, Clipping, Culling -> Dreiecksliste ---- */
  for (int pass = 0; pass < 2; pass++)       /* Pass 0: opake Objekte, Pass 1: Blend-Objekte (Partikel) */
  for (int ii = 0; ii < scene->ninstances; ii++) {
    const ts_instance *in = &scene->instances[ii];
    if (!(in->flags & TS_INST_VISIBLE)) continue;
    if (((in->flags & TS_INST_BLEND) != 0) != (pass == 1)) continue;
    if (in->mesh < 0 || in->mesh >= r->nmeshes || !r->meshes[in->mesh].valid) continue;
    const mesh_t *m = &r->meshes[in->mesh];

    mat4 model = in->transform;
    if (in->path) model = m4_mul(ts_path_eval(in->path, scene->time + in->time_offset), model);

    vs_uniforms u;
    mat4 mv = m4_mul(scene->camera.view, model);
    u.model = model;
    u.mvp = m4_mul(scene->camera.proj, mv);
    u.nmat_w = m4_normal_matrix(model);
    u.nmat_v = m4_normal_matrix(mv);

    c.double_sided = (in->flags & TS_INST_DOUBLE_SIDED) != 0;
    c.unlit = (in->flags & TS_INST_UNLIT) != 0;
    c.tint = in->tint;
    c.blend = (in->flags & TS_INST_BLEND) != 0 && s->view_mode == TS_VIEW_TEXTURED; c.alpha = in->alpha;
    c.tex = (in->texture >= 0 && in->texture < r->ntexs && r->texs[in->texture].valid) ? &r->texs[in->texture] : NULL;

    /* --- Instanz-Culling: AABB-Ecken gegen Frustum --- */
    if (m->nverts > 0) {
      int all = 0x3F;
      for (int k = 0; k < 8 && all; k++) {
        vec3 corner = v3((k & 1) ? m->bmax.x : m->bmin.x, (k & 2) ? m->bmax.y : m->bmin.y, (k & 4) ? m->bmax.z : m->bmin.z);
        vec4 cc = m4_mul_v4(u.mvp, v4_from3(corner, 1.0f));
        all &= outcode(&cc);
      }
      if (all) { r->st_in += (int)(m->nidx / 3); continue; }
    }

    if (r->nctx == r->capctx) { r->capctx = r->capctx ? r->capctx * 2 : 256; r->ctxs = ts_xrealloc(r->ctxs, (size_t)r->capctx * sizeof(draw_ctx)); }
    int ctx_index = r->nctx++;
    r->ctxs[ctx_index] = c;

    /* --- Vertex-Shader ueber die ganze Mesh (Ausgabe in die Arena) --- */
    size_t base = arena_alloc(r, m->nverts);
    for (uint32_t v = 0; v < m->nverts; v++) {
      vertex_shader(&m->verts[v], &u, &r->ar_v[base + v]);
      to_screen(&c, &r->ar_v[base + v], &r->ar_s[base + v]);
    }

    /* --- Dreiecke: Clipping -> Culling -> Dreiecksliste --- */
    for (uint32_t t = 0; t + 2 < m->nidx; t += 3) {
      uint32_t i0 = m->idx[t], i1 = m->idx[t + 1], i2 = m->idx[t + 2];
      if (i0 >= m->nverts || i1 >= m->nverts || i2 >= m->nverts) continue;
      r->st_in++;
      const vtx *a = &r->ar_v[base + i0], *b = &r->ar_v[base + i1], *d = &r->ar_v[base + i2];
      int o0 = outcode(&a->clip), o1 = outcode(&b->clip), o2 = outcode(&d->clip);
      if (o0 & o1 & o2) continue;                 /* komplett ausserhalb */
      if (o0 | o1 | o2) {
        vtx poly[16];
        poly[0] = *a; poly[1] = *b; poly[2] = *d;
        int n = clip_polygon(poly, 3);
        if (n < 3) continue;
        emit_polygon(&c, ctx_index, poly, n, &r->st_drawn);   /* kann die Arena vergroessern: a,b,d nicht mehr benutzen */
      } else {
        emit_tri(&c, ctx_index, (uint32_t)(base + i0), (uint32_t)(base + i1), (uint32_t)(base + i2), &r->st_drawn);
      }
    }
  }

  double tA = SDL_GetPerformanceCounter();
  /* ---- Phase B (parallel): Zeilenbaender rastern ---- */
  bin_tris(r, nb);
  ts_pool_run(r->pool, nb, raster_band, &bj);

  double tB = SDL_GetPerformanceCounter();
  /* --- Post-Processing + Ausgabe --- */
  post_process(r, s, scene->dt);
  if (scene->ui && scene->nui > 0) draw_ui(r, scene->ui, scene->nui);
  if (getenv("TS_PROF")) { double f = 1000.0 / SDL_GetPerformanceFrequency(); fprintf(stderr, "A %.1f  B %.1f  post+ui %.1f ms  tris %zu\n", (tA - tS) * f, (tB - tA) * f, (SDL_GetPerformanceCounter() - tB) * f, r->ntris); }
  SDL_UpdateTexture(r->sdl_tex, NULL, r->out, W * (int)sizeof(uint32_t));
  SDL_RenderClear(r->sdl);
  SDL_RenderCopy(r->sdl, r->sdl_tex, NULL, NULL);
  SDL_RenderPresent(r->sdl);
}

static int sw_screenshot(ts_renderer *r, const char *path) {
  FILE *f = fopen(path, "wb");
  if (!f) return 0;
  fprintf(f, "P6\n%d %d\n255\n", r->W, r->H);
  for (size_t i = 0; i < (size_t)r->W * r->H; i++) {
    uint32_t p = r->out[i];
    unsigned char rgb[3] = {(unsigned char)(p >> 16), (unsigned char)(p >> 8), (unsigned char)p};
    fwrite(rgb, 1, 3, f);
  }
  fclose(f);
  return 1;
}

const ts_backend ts_backend_software = {
  "software", 0,
  sw_create, sw_destroy, sw_resize,
  sw_mesh_create, sw_mesh_destroy,
  sw_texture_create, sw_texture_destroy,
  sw_render, sw_stats, sw_screenshot
};

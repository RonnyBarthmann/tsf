/* swfast_renderer.c - "software_fast": auf Geschwindigkeit optimierter Software-Renderer
 *
 * Gleiche Schnittstelle wie der Referenz-Renderer ("software"), aber komplett eigene Pipeline.
 * Bewusste Vereinfachungen (Performance geht vor Aussehen, KEINE Aufloesungsreduktion):
 *   - Texturen: nearest, Mip-Level je 16-Pixel-Segment, 8 Bit/Kanal (sqrt-kodiert)
 *   - Beleuchtung je Vertex (Gouraud), Licht/Textur-Multiplikation in der Gamma-2-Domaene
 *   - Perspektivkorrektur nur an Segmentgrenzen (16 px), dazwischen affin (Fixed-Point)
 *   - Nebel/Schatten werden je Segment ausgewertet; Blending ungenau (Gamma-Domaene)
 *   - Dithering: geordnet (Bayer 8x8) statt Fehlerdiffusion
 *
 * Ablauf eines Frames:
 *   1. Schatten-Karte (optional, parallel in Zeilenbaendern)
 *   2. Geometrie: Vertex-Stufe, Clipping, Culling, Dreiecks-Setup (Ebenengleichungen) -> Dreiecksliste
 *   3. Binning in 64x64-Tiles
 *   4. Parallel pro Tile: Clear + Raster in ein 3x10-Bit-Pixelformat (uint32: r | g<<10 | b<<20)
 *   5. Auto-Exposure aus Subsampling, LUT (Exposure+Tonemap+sRGB) bauen
 *   6. Parallel pro Tile: Resolve (LUT, Bayer-Dithering, Bit-Reduktion) -> ARGB8888
 *   7. UI-Overlay, Present
 *
 * Pixelraum: Gamma 2.0 (Wert = sqrt(linear) * 255; 255 = 1.0, bis 1023 = 16.0 HDR).
 *   Textur(sqrt) * Licht(sqrt) = sqrt(Textur*Licht): eine Multiplikation je Kanal, keine Tabelle im Raster-Loop.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>
#include <stdint.h>
#include <SDL.h>
#include "render/render.h"
#include "render/font.h"
#include "core/util.h"
#include "core/threadpool.h"

#define TILE 64
#define MAX_WORKERS 32
#define GUARD 8.0f             /* Guardband: Clipping in x/y erst ausserhalb +-GUARD*w */

/* ====================================================================== */
/* Datentypen                                                             */
/* ====================================================================== */

typedef struct { uint32_t *px; int lw, lh, wmask, hmask, w, h; } fx_level;
typedef struct { int valid, nlevels, w0, h0; fx_level lv[16]; } fx_tex;
typedef struct { int valid; uint32_t nverts, nidx; ts_vertex *verts; uint32_t *idx; vec3 bmin, bmax; } fx_mesh;

/* Vertex nach der Vertex-Stufe. Die ersten F_NLERP Werte werden beim Clippen interpoliert. */
enum {
  F_CX, F_CY, F_CZ, F_CW, F_U, F_V,
  F_N0, F_N1, F_N2,          /* Textured: N0 = dot(n, L); Normalen-Modi: Normale; Z-Buffer-Hoehe: N0 = Welt-y */
  F_C0, F_C1, F_C2,          /* Textured: sqrt(tint*vertexcolor) */
  F_L0, F_L1, F_L2,          /* Licht-Raum-Koordinaten (Schatten) */
  F_NLERP,
  F_SX = F_NLERP, F_SY, F_SZ, F_IW,
  F_NF
};
typedef struct { float f[F_NF]; } fv;

/* Attribut-Ebenen pro Dreieck: a(x,y) = a0 + ax*(x-x0) + ay*(y-y0) */
enum { A_Z, A_IW, A_UW, A_VW, A_R, A_G, A_B, A_K, A_LX, A_LY, A_LD, A_N };

enum { KIND_FLAT, KIND_TEX, KIND_ZBUF };
enum { TF_FOG = 1, TF_SHADOW = 2, TF_BLEND = 4, TF_HEIGHT = 8 };

typedef struct {
  float x0, y0, x1, y1, y2;          /* sortierte Vertex-Positionen (oben, Mitte, unten) */
  float d01, d12, d02;               /* dx/dy der Kanten */
  float pl[A_N][3];                  /* Ebenen: a0, ax, ay */
  int yfirst, ylast;                 /* Pixelzeilen (inklusive) */
  int minx, maxx;
  const fx_tex *tex;
  float alpha;
  float bias;                        /* Schatten-Bias (m) */
  uint8_t kind, tflags;
} rtri;

typedef struct { float x0, y0, z0, iw0, x1, y1, z1, iw1; } rline;

typedef struct {
  const fx_tex *tex; uint32_t flags; float alpha; vec3 tint;
  mat4 model, mvp, nmw, nmv;
} ictx;

/* Konstanten eines Frames */
typedef struct {
  int W, H, view, hdr, ortho;
  float oa, ob;
  float fog_density; int fog_rgb[3];
  /* Schatten */
  int shadow; vec3 sc, slr, slu, sld; float sR, sk; int sS; const float *sm;
  /* Z-Buffer-Ansicht */
  float zn, zf, zmin_h, zmax_h; int zheight;
  float znear;
  /* Licht-Tabellen (Index = dot*255) */
  float T[256][3];        /* sqrt(ambient + lcol*d) */
  float K[256];           /* Schatten-Verhaeltnis (sqrt(amb/(amb+lcol*d))) */
  vec3 ldir;
} fctx;

struct ts_renderer {
  SDL_Window *win; SDL_Renderer *sdl; SDL_Texture *sdl_tex;
  int W, H, ntx, nty;
  uint32_t *fb;           /* 3x10 Bit */
  uint32_t *out;          /* ARGB8888 */
  float *wdepth;          /* MAX_WORKERS * TILE*TILE */

  fx_mesh *meshes; int nmeshes, capmeshes;
  fx_tex *texs; int ntexs, captexs;

  fv *av; size_t nav, capav;
  rtri *tris; size_t ntris, captris;
  rline *lines; size_t nlines, caplines;
  ictx *ctxs; int nctx, capctx;
  uint32_t *bin_idx; size_t cap_bin; uint32_t *bin_start; int cap_bins;
  uint32_t *bin_fill;

  /* Schattenkarte */
  float *sm; int smS;
  struct stri_s *stris; size_t nstris, capstris; uint32_t *sbin_idx; size_t cap_sbin; uint32_t sbin_start[258];
  float *shtmp; size_t capshtmp;

  ts_pool *pool; int nthreads_req;
  fctx fc;
  float bg_rgb[3];         /* Hintergrund (Pixelraum, 0..1023) */
  int bg_packed_ok; uint32_t bg_packed;
  /* Resolve */
  uint16_t lut16[1024]; uint8_t lut8[1024]; uint8_t expand[256]; int levels; int use_fast8;
  const ts_render_settings *rs;
  float exposure; int exposure_init;
  int st_in, st_drawn;
  float logl[1024], lin[1024];
  double prof[8];
};

/* ====================================================================== */
/* Hilfsfunktionen                                                        */
/* ====================================================================== */

static inline float fsqrt(float x) { return x > 0 ? sqrtf(x) : 0.0f; }
static inline int imin(int a, int b) { return a < b ? a : b; }
static inline int imax(int a, int b) { return a > b ? a : b; }

static inline uint32_t pack10(int r, int g, int b) {
  if (r > 1023) r = 1023;
  if (g > 1023) g = 1023;
  if (b > 1023) b = 1023;
  if (r < 0) r = 0;
  if (g < 0) g = 0;
  if (b < 0) b = 0;
  return (uint32_t)r | ((uint32_t)g << 10) | ((uint32_t)b << 20);
}

/* ====================================================================== */
/* Texturen & Meshes                                                      */
/* ====================================================================== */

static inline uint8_t enc8(float x) {            /* linear -> sqrt-kodiert 8 Bit */
  if (x <= 0) return 0;
  if (x >= 1) return 255;
  return (uint8_t)(sqrtf(x) * 255.0f + 0.5f);
}

static int pow2_ge(int v) { int p = 1; while (p < v) p <<= 1; return p > 1024 ? 1024 : p; }
static int log2i(int v) { int l = 0; while ((1 << l) < v) l++; return l; }

static ts_tex_id fx_texture_create(ts_renderer *r, const ts_texture_desc *d) {
  int id = -1;
  for (int i = 0; i < r->ntexs; i++) if (!r->texs[i].valid) { id = i; break; }
  if (id < 0) {
    fx_tex z; memset(&z, 0, sizeof z);
    TS_ARR_PUSH(r->texs, r->ntexs, r->captexs, z);
    id = r->ntexs - 1;
  }
  fx_tex *t = &r->texs[id]; memset(t, 0, sizeof *t);
  t->valid = 1; t->w0 = d->w; t->h0 = d->h;
  /* Mip-Kette in float (Box-Filter), dann je Ebene auf pow2 nearest-resampeln und kodieren */
  int w = d->w, h = d->h;
  float *cur = ts_xmalloc((size_t)w * h * 3 * sizeof(float));
  memcpy(cur, d->rgb, (size_t)w * h * 3 * sizeof(float));
  int lvl = 0;
  for (;;) {
    fx_level *L = &t->lv[lvl];
    int pw = pow2_ge(w), ph = pow2_ge(h);
    L->w = pw; L->h = ph; L->lw = log2i(pw); L->lh = log2i(ph); L->wmask = pw - 1; L->hmask = ph - 1;
    L->px = ts_xmalloc((size_t)pw * ph * sizeof(uint32_t));
    for (int y = 0; y < ph; y++) for (int x = 0; x < pw; x++) {
      int sx = (int)((long)x * w / pw), sy = (int)((long)y * h / ph);
      const float *p = &cur[((size_t)sy * w + sx) * 3];
      L->px[(size_t)y * pw + x] = (uint32_t)enc8(p[0]) | ((uint32_t)enc8(p[1]) << 8) | ((uint32_t)enc8(p[2]) << 16);
    }
    lvl++;
    if ((w <= 1 && h <= 1) || lvl >= 12) break;
    int nw = w > 1 ? w / 2 : 1, nh = h > 1 ? h / 2 : 1;
    float *nx = ts_xmalloc((size_t)nw * nh * 3 * sizeof(float));
    for (int y = 0; y < nh; y++) for (int x = 0; x < nw; x++)
      for (int c = 0; c < 3; c++) {
        int x0 = w > 1 ? x * 2 : 0, y0 = h > 1 ? y * 2 : 0, x1 = w > 1 ? x0 + 1 : 0, y1 = h > 1 ? y0 + 1 : 0;
        nx[((size_t)y * nw + x) * 3 + c] = 0.25f * (cur[((size_t)y0 * w + x0) * 3 + c] + cur[((size_t)y0 * w + x1) * 3 + c] +
                                                    cur[((size_t)y1 * w + x0) * 3 + c] + cur[((size_t)y1 * w + x1) * 3 + c]);
      }
    free(cur); cur = nx; w = nw; h = nh;
  }
  free(cur);
  t->nlevels = lvl;
  return id;
}

static void fx_texture_destroy(ts_renderer *r, ts_tex_id id) {
  if (id < 0 || id >= r->ntexs || !r->texs[id].valid) return;
  for (int l = 0; l < r->texs[id].nlevels; l++) free(r->texs[id].lv[l].px);
  memset(&r->texs[id], 0, sizeof(fx_tex));
}

static ts_mesh_id fx_mesh_create(ts_renderer *r, const ts_mesh_desc *d) {
  int id = -1;
  for (int i = 0; i < r->nmeshes; i++) if (!r->meshes[i].valid) { id = i; break; }
  if (id < 0) {
    fx_mesh z; memset(&z, 0, sizeof z);
    TS_ARR_PUSH(r->meshes, r->nmeshes, r->capmeshes, z);
    id = r->nmeshes - 1;
  }
  fx_mesh *m = &r->meshes[id];
  m->valid = 1; m->nverts = d->nverts; m->nidx = d->nindices;
  m->verts = ts_xmalloc((size_t)d->nverts * sizeof(ts_vertex)); memcpy(m->verts, d->verts, (size_t)d->nverts * sizeof(ts_vertex));
  m->idx = ts_xmalloc((size_t)d->nindices * sizeof(uint32_t)); memcpy(m->idx, d->indices, (size_t)d->nindices * sizeof(uint32_t));
  m->bmin = v3(FLT_MAX, FLT_MAX, FLT_MAX); m->bmax = v3(-FLT_MAX, -FLT_MAX, -FLT_MAX);
  for (uint32_t i = 0; i < d->nverts; i++) {
    vec3 p = d->verts[i].pos;
    m->bmin = v3(fminf(m->bmin.x, p.x), fminf(m->bmin.y, p.y), fminf(m->bmin.z, p.z));
    m->bmax = v3(fmaxf(m->bmax.x, p.x), fmaxf(m->bmax.y, p.y), fmaxf(m->bmax.z, p.z));
  }
  return id;
}

static void fx_mesh_destroy(ts_renderer *r, ts_mesh_id id) {
  if (id < 0 || id >= r->nmeshes || !r->meshes[id].valid) return;
  free(r->meshes[id].verts); free(r->meshes[id].idx);
  memset(&r->meshes[id], 0, sizeof(fx_mesh));
}

/* ====================================================================== */
/* Geometrie: Projektion, Clipping, Dreiecks-Setup                        */
/* ====================================================================== */

static inline void project_vertex(const fctx *fc, fv *v) {
  float w = v->f[F_CW];
  if (w <= 1e-7f) { v->f[F_SX] = v->f[F_SY] = 0; v->f[F_SZ] = 2; v->f[F_IW] = 0; return; }
  float iw = 1.0f / w;
  float sx = (v->f[F_CX] * iw * 0.5f + 0.5f) * fc->W;
  float sy = (1.0f - (v->f[F_CY] * iw * 0.5f + 0.5f)) * fc->H;
  v->f[F_SX] = floorf(sx * 16.0f + 0.5f) * (1.0f / 16.0f);      /* Subpixel-Snapping 1/16 */
  v->f[F_SY] = floorf(sy * 16.0f + 0.5f) * (1.0f / 16.0f);
  v->f[F_SZ] = v->f[F_CZ] * iw; v->f[F_IW] = iw;
}

static inline float clip_dist(const fv *v, int k) {
  const float *f = v->f;
  switch (k) {
    case 0: return f[F_CW] + f[F_CZ];
    case 1: return f[F_CW] - f[F_CZ];
    case 2: return GUARD * f[F_CW] + f[F_CX];
    case 3: return GUARD * f[F_CW] - f[F_CX];
    case 4: return GUARD * f[F_CW] + f[F_CY];
    default: return GUARD * f[F_CW] - f[F_CY];
  }
}

static int clip_poly(fv *poly, int n) {
  fv tmp[16];
  for (int k = 0; k < 6 && n >= 3; k++) {
    int m = 0;
    for (int i = 0; i < n; i++) {
      const fv *a = &poly[i], *b = &poly[(i + 1) % n];
      float da = clip_dist(a, k), db = clip_dist(b, k);
      if (da >= 0) tmp[m++] = *a;
      if ((da >= 0) != (db >= 0)) {
        float t = da / (da - db);
        fv o; for (int j = 0; j < F_NLERP; j++) o.f[j] = a->f[j] + (b->f[j] - a->f[j]) * t;
        tmp[m++] = o;
        if (m >= 15) break;
      }
    }
    memcpy(poly, tmp, (size_t)m * sizeof(fv)); n = m;
  }
  return n;
}

static inline int frustum_out(const fv *v) {
  const float *f = v->f; int o = 0;
  o |= (f[F_CW] + f[F_CX] < 0) ? 1 : 0;  o |= (f[F_CW] - f[F_CX] < 0) ? 2 : 0;
  o |= (f[F_CW] + f[F_CY] < 0) ? 4 : 0;  o |= (f[F_CW] - f[F_CY] < 0) ? 8 : 0;
  o |= (f[F_CW] + f[F_CZ] < 0) ? 16 : 0; o |= (f[F_CW] - f[F_CZ] < 0) ? 32 : 0;
  return o;
}
static inline int guard_out(const fv *v) {          /* ausserhalb Guardband oder Near/Far -> clippen */
  const float *f = v->f; int o = 0;
  o |= (GUARD * f[F_CW] + f[F_CX] < 0) | (GUARD * f[F_CW] - f[F_CX] < 0) | (GUARD * f[F_CW] + f[F_CY] < 0) | (GUARD * f[F_CW] - f[F_CY] < 0);
  o |= (f[F_CW] + f[F_CZ] < 0) | (f[F_CW] - f[F_CZ] < 0) | (f[F_CW] < 1e-6f);
  return o;
}

static inline void make_plane(float *pl, float a0, float a1, float a2, float dx1, float dy1, float dx2, float dy2, float idet) {
  float d1 = a1 - a0, d2 = a2 - a0;
  pl[0] = a0; pl[1] = (d1 * dy2 - d2 * dy1) * idet; pl[2] = (d2 * dx1 - d1 * dx2) * idet;
}

static void add_line(ts_renderer *r, const fv *a, const fv *b) {
  if (r->nlines == r->caplines) { r->caplines = r->caplines ? r->caplines * 2 : 4096; r->lines = ts_xrealloc(r->lines, r->caplines * sizeof(rline)); }
  rline *l = &r->lines[r->nlines++];
  l->x0 = a->f[F_SX]; l->y0 = a->f[F_SY]; l->z0 = a->f[F_SZ]; l->iw0 = a->f[F_IW];
  l->x1 = b->f[F_SX]; l->y1 = b->f[F_SY]; l->z1 = b->f[F_SZ]; l->iw1 = b->f[F_IW];
}

/* Dreieck: Culling, Setup (Ebenen) und in die Dreiecksliste */
static void setup_tri(ts_renderer *r, const fctx *fc, const ictx *cx, const fv *pa, const fv *pb, const fv *pc, int *drawn) {
  float det = (pb->f[F_SX] - pa->f[F_SX]) * (pc->f[F_SY] - pa->f[F_SY]) - (pc->f[F_SX] - pa->f[F_SX]) * (pb->f[F_SY] - pa->f[F_SY]);
  if (fabsf(det) < 1e-6f) return;
  int back = det > 0;
  if (back && !(cx->flags & TS_INST_DOUBLE_SIDED)) return;
  (*drawn)++;
  if (fc->view == TS_VIEW_WIREFRAME) {
    add_line(r, pa, pb); add_line(r, pb, pc); add_line(r, pc, pa);
    return;
  }
  /* nach y sortieren */
  const fv *v0 = pa, *v1 = pb, *v2 = pc, *t;
  if (v0->f[F_SY] > v1->f[F_SY]) { t = v0; v0 = v1; v1 = t; }
  if (v1->f[F_SY] > v2->f[F_SY]) { t = v1; v1 = v2; v2 = t; }
  if (v0->f[F_SY] > v1->f[F_SY]) { t = v0; v0 = v1; v1 = t; }
  float x0 = v0->f[F_SX], y0 = v0->f[F_SY], x1 = v1->f[F_SX], y1 = v1->f[F_SY], x2 = v2->f[F_SX], y2 = v2->f[F_SY];
  int yfirst = (int)ceilf(y0 - 0.5f), ylast = (int)ceilf(y2 - 0.5f) - 1;
  if (yfirst < 0) yfirst = 0;
  if (ylast > fc->H - 1) ylast = fc->H - 1;
  if (yfirst > ylast) return;
  float mnx = fminf(x0, fminf(x1, x2)), mxx = fmaxf(x0, fmaxf(x1, x2));
  int minx = (int)floorf(mnx), maxx = (int)ceilf(mxx);
  if (minx < 0) minx = 0;
  if (maxx > fc->W - 1) maxx = fc->W - 1;
  if (minx > maxx) return;

  if (r->ntris == r->captris) { r->captris = r->captris ? r->captris * 2 : 32768; r->tris = ts_xrealloc(r->tris, r->captris * sizeof(rtri)); }
  rtri *T = &r->tris[r->ntris++];
  T->x0 = x0; T->y0 = y0; T->x1 = x1; T->y1 = y1; T->y2 = y2;
  float dy01 = y1 - y0, dy12 = y2 - y1, dy02 = y2 - y0;
  T->d01 = dy01 > 0 ? (x1 - x0) / dy01 : 0; T->d12 = dy12 > 0 ? (x2 - x1) / dy12 : 0; T->d02 = dy02 > 0 ? (x2 - x0) / dy02 : 0;
  T->yfirst = yfirst; T->ylast = ylast; T->minx = minx; T->maxx = maxx;
  T->tex = NULL; T->alpha = cx->alpha; T->bias = 0;

  const float dx1 = x1 - x0, dy1 = dy01, dx2 = x2 - x0, dy2 = dy02;
  const float idet = 1.0f / (dx1 * dy2 - dx2 * dy1);
  const fv *vs[3] = {v0, v1, v2};
  float za[3], iwa[3];
  for (int i = 0; i < 3; i++) { za[i] = vs[i]->f[F_SZ]; iwa[i] = vs[i]->f[F_IW]; }
  make_plane(T->pl[A_Z], za[0], za[1], za[2], dx1, dy1, dx2, dy2, idet);
  make_plane(T->pl[A_IW], iwa[0], iwa[1], iwa[2], dx1, dy1, dx2, dy2, idet);

  const int blend = (cx->flags & TS_INST_BLEND) != 0 && fc->view == TS_VIEW_TEXTURED;
  uint8_t tf = 0;
  if (fc->view == TS_VIEW_ZBUFFER) {
    T->kind = KIND_ZBUF;
    if (fc->zheight) {
      float a[3]; for (int i = 0; i < 3; i++) a[i] = vs[i]->f[F_N0] * iwa[i];
      make_plane(T->pl[A_LX], a[0], a[1], a[2], dx1, dy1, dx2, dy2, idet); tf |= TF_HEIGHT;
    }
    T->tflags = tf;
    return;
  }
  const float bs = back ? -1.0f : 1.0f;
  float L[3][3], K[3] = {0, 0, 0}, dsum = 0;
  if (fc->view == TS_VIEW_TEXTURED) {
    const int unlit = (cx->flags & TS_INST_UNLIT) != 0;
    for (int i = 0; i < 3; i++) {
      const float *f = vs[i]->f;
      if (unlit) { for (int c = 0; c < 3; c++) L[i][c] = f[F_C0 + c]; }
      else {
        float d = bs * f[F_N0]; d = d < 0 ? 0 : (d > 1 ? 1 : d);
        int dq = (int)(d * 255.0f + 0.5f);
        for (int c = 0; c < 3; c++) { float v = f[F_C0 + c] * fc->T[dq][c]; L[i][c] = v > 2.99f ? 2.99f : v; }
        K[i] = fc->K[dq]; dsum += d;
      }
    }
    T->tex = cx->tex;
    T->kind = cx->tex ? KIND_TEX : KIND_FLAT;
    if (fc->fog_density > 0 && !fc->ortho) tf |= TF_FOG;
    if (blend) tf |= TF_BLEND;
    else if (fc->shadow && !unlit) { tf |= TF_SHADOW; T->bias = 0.08f + 0.30f * (1.0f - dsum * (1.0f / 3.0f)); }
    if (cx->tex) {
      float a[3];
      for (int i = 0; i < 3; i++) a[i] = vs[i]->f[F_U] * iwa[i];
      make_plane(T->pl[A_UW], a[0], a[1], a[2], dx1, dy1, dx2, dy2, idet);
      for (int i = 0; i < 3; i++) a[i] = vs[i]->f[F_V] * iwa[i];
      make_plane(T->pl[A_VW], a[0], a[1], a[2], dx1, dy1, dx2, dy2, idet);
    }
    if (tf & TF_SHADOW) {
      make_plane(T->pl[A_K], K[0], K[1], K[2], dx1, dy1, dx2, dy2, idet);
      for (int c = 0; c < 3; c++) {
        float a[3]; for (int i = 0; i < 3; i++) a[i] = vs[i]->f[F_L0 + c] * iwa[i];
        make_plane(T->pl[A_LX + c], a[0], a[1], a[2], dx1, dy1, dx2, dy2, idet);
      }
    }
  } else {                       /* Normalen-Modi: Normale -> Farbe */
    for (int i = 0; i < 3; i++) for (int c = 0; c < 3; c++) L[i][c] = bs * vs[i]->f[F_N0 + c] * 0.5f + 0.5f;
    T->kind = KIND_FLAT;
  }
  for (int c = 0; c < 3; c++) make_plane(T->pl[A_R + c], L[0][c], L[1][c], L[2][c], dx1, dy1, dx2, dy2, idet);
  T->tflags = tf;
}

/* Polygon (nach Clipping) als Faecher / bei Wireframe als Umriss */
static void emit_poly(ts_renderer *r, const fctx *fc, const ictx *cx, fv *poly, int n, int *drawn) {
  for (int i = 0; i < n; i++) project_vertex(fc, &poly[i]);
  if (fc->view == TS_VIEW_WIREFRAME) {
    float area = 0;
    for (int i = 0; i < n; i++) { int j = (i + 1) % n; area += poly[i].f[F_SX] * poly[j].f[F_SY] - poly[j].f[F_SX] * poly[i].f[F_SY]; }
    if (fabsf(area) < 1e-6f || (area > 0 && !(cx->flags & TS_INST_DOUBLE_SIDED))) return;
    (*drawn)++;
    for (int i = 0; i < n; i++) add_line(r, &poly[i], &poly[(i + 1) % n]);
    return;
  }
  for (int i = 1; i + 1 < n; i++) setup_tri(r, fc, cx, &poly[0], &poly[i], &poly[i + 1], drawn);
}

static void build_light_tables(fctx *fc, const ts_light *l) {
  for (int q = 0; q < 256; q++) {
    float d = q / 255.0f;
    fc->T[q][0] = fsqrt(l->ambient.x + l->color.x * d);
    fc->T[q][1] = fsqrt(l->ambient.y + l->color.y * d);
    fc->T[q][2] = fsqrt(l->ambient.z + l->color.z * d);
    float am = l->ambient.y > 1e-5f ? l->ambient.y : 1e-5f;
    fc->K[q] = fsqrt(am / (am + l->color.y * d));
  }
}

/* ====================================================================== */
/* Instanzen -> Dreiecksliste                                             */
/* ====================================================================== */

static void geo_instance(ts_renderer *r, const ts_scene *sc, const ts_instance *in) {
  fctx *fc = &r->fc;
  const fx_mesh *m = &r->meshes[in->mesh];
  mat4 model = in->transform;
  if (in->path) model = m4_mul(ts_path_eval(in->path, sc->time + in->time_offset), model);
  mat4 mv = m4_mul(sc->camera.view, model);
  mat4 mvp = m4_mul(sc->camera.proj, mv);

  /* Instanz-Culling (AABB-Ecken) */
  if (m->nverts > 0) {
    int all = 0x3F;
    for (int k = 0; k < 8 && all; k++) {
      vec3 cr = v3((k & 1) ? m->bmax.x : m->bmin.x, (k & 2) ? m->bmax.y : m->bmin.y, (k & 4) ? m->bmax.z : m->bmin.z);
      vec4 c = m4_mul_v4(mvp, v4_from3(cr, 1.0f));
      fv t; t.f[F_CX] = c.x; t.f[F_CY] = c.y; t.f[F_CZ] = c.z; t.f[F_CW] = c.w;
      all &= frustum_out(&t);
    }
    if (all) { r->st_in += (int)(m->nidx / 3); return; }
  }

  ictx cx; memset(&cx, 0, sizeof cx);
  cx.tex = (in->texture >= 0 && in->texture < r->ntexs && r->texs[in->texture].valid) ? &r->texs[in->texture] : NULL;
  cx.flags = in->flags; cx.alpha = in->alpha;
  const int view = fc->view;
  const int unlit = (in->flags & TS_INST_UNLIT) != 0;
  const int blend = (in->flags & TS_INST_BLEND) != 0 && view == TS_VIEW_TEXTURED;
  const int want_shadow = fc->shadow && !unlit && !blend && view == TS_VIEW_TEXTURED;
  mat4 nmw = m4_normal_matrix(model), nmv = nmw;
  if (view == TS_VIEW_NORMALS_VIEW) nmv = m4_normal_matrix(mv);

  if ((size_t)(r->nav + m->nverts) > r->capav) { r->capav = (r->nav + m->nverts) * 2 + 4096; r->av = ts_xrealloc(r->av, r->capav * sizeof(fv)); }
  size_t base = r->nav; r->nav += m->nverts;
  const vec3 ld = fc->ldir;
  for (uint32_t i = 0; i < m->nverts; i++) {
    const ts_vertex *sv = &m->verts[i];
    fv *o = &r->av[base + i];
    vec4 c = m4_mul_v4(mvp, v4_from3(sv->pos, 1.0f));
    o->f[F_CX] = c.x; o->f[F_CY] = c.y; o->f[F_CZ] = c.z; o->f[F_CW] = c.w;
    o->f[F_U] = sv->uv.x; o->f[F_V] = sv->uv.y;
    o->f[F_N0] = o->f[F_N1] = o->f[F_N2] = 0; o->f[F_C0] = o->f[F_C1] = o->f[F_C2] = 0; o->f[F_L0] = o->f[F_L1] = o->f[F_L2] = 0;
    if (view == TS_VIEW_TEXTURED) {
      if (!unlit) { vec3 n = v3_norm(m4_dir(nmw, sv->normal)); o->f[F_N0] = v3_dot(n, ld); }
      o->f[F_C0] = fsqrt(sv->color.x * in->tint.x); o->f[F_C1] = fsqrt(sv->color.y * in->tint.y); o->f[F_C2] = fsqrt(sv->color.z * in->tint.z);
      if (want_shadow) {
        vec3 d = v3_sub(m4_point(model, sv->pos), fc->sc);
        o->f[F_L0] = v3_dot(d, fc->slr); o->f[F_L1] = v3_dot(d, fc->slu); o->f[F_L2] = v3_dot(d, fc->sld);
      }
    } else if (view == TS_VIEW_NORMALS_VIEW || view == TS_VIEW_NORMALS_WORLD) {
      vec3 n = v3_norm(m4_dir(view == TS_VIEW_NORMALS_VIEW ? nmv : nmw, sv->normal));
      o->f[F_N0] = n.x; o->f[F_N1] = n.y; o->f[F_N2] = n.z;
    } else if (view == TS_VIEW_ZBUFFER && fc->zheight) {
      o->f[F_N0] = m4_point(model, sv->pos).y;
    }
    project_vertex(fc, o);
  }
  if (r->nctx == r->capctx) { r->capctx = r->capctx ? r->capctx * 2 : 256; r->ctxs = ts_xrealloc(r->ctxs, (size_t)r->capctx * sizeof(ictx)); }
  r->ctxs[r->nctx++] = cx;

  for (uint32_t t = 0; t + 2 < m->nidx; t += 3) {
    uint32_t i0 = m->idx[t], i1 = m->idx[t + 1], i2 = m->idx[t + 2];
    if (i0 >= m->nverts || i1 >= m->nverts || i2 >= m->nverts) continue;
    r->st_in++;
    const fv *a = &r->av[base + i0], *b = &r->av[base + i1], *d = &r->av[base + i2];
    if (frustum_out(a) & frustum_out(b) & frustum_out(d)) continue;
    if (guard_out(a) | guard_out(b) | guard_out(d)) {
      fv poly[16]; poly[0] = *a; poly[1] = *b; poly[2] = *d;
      int n = clip_poly(poly, 3);
      if (n >= 3) emit_poly(r, fc, &cx, poly, n, &r->st_drawn);
    } else {
      setup_tri(r, fc, &cx, a, b, d, &r->st_drawn);
    }
  }
}

/* ====================================================================== */
/* Schattenkarte (Tiefe = Abstand zur Lichtebene, max-Test)               */
/* ====================================================================== */

typedef struct stri_s { float x[3], y[3], z[3]; int miny, maxy; } stri_t;
typedef struct { ts_renderer *r; int S; } sm_job;
#define SM_BAND 16

static void sm_band(void *ud, int job, int worker) {
  (void)worker;
  sm_job *sj = (sm_job *)ud; ts_renderer *r = sj->r; int S = sj->S;
  int y0 = job * SM_BAND, y1 = imin(S, y0 + SM_BAND);
  for (size_t i = (size_t)y0 * S; i < (size_t)y1 * S; i++) r->sm[i] = -1e9f;
  for (uint32_t k = r->sbin_start[job]; k < r->sbin_start[job + 1]; k++) {
    const stri_t *t = &r->stris[r->sbin_idx[k]];
    float det = (t->x[1] - t->x[0]) * (t->y[2] - t->y[0]) - (t->x[2] - t->x[0]) * (t->y[1] - t->y[0]);
    if (fabsf(det) < 1e-9f) continue;
    float idet = 1.0f / det;
    int minx = imax(0, (int)floorf(fminf(t->x[0], fminf(t->x[1], t->x[2]))));
    int maxx = imin(S - 1, (int)ceilf(fmaxf(t->x[0], fmaxf(t->x[1], t->x[2]))));
    int miny = imax(t->miny, y0), maxy = imin(t->maxy, y1 - 1);
    /* Ebene z(x,y) */
    float dx1 = t->x[1] - t->x[0], dy1 = t->y[1] - t->y[0], dx2 = t->x[2] - t->x[0], dy2 = t->y[2] - t->y[0];
    float dz1 = t->z[1] - t->z[0], dz2 = t->z[2] - t->z[0];
    float zx = (dz1 * dy2 - dz2 * dy1) * idet, zy = (dz2 * dx1 - dz1 * dx2) * idet;
    /* Kantenfunktionen inkrementell */
    float e0x = -dy1 * 0 ;  (void)e0x;
    for (int y = miny; y <= maxy; y++) {
      float py = y + 0.5f;
      /* Spanne aus den 3 Kanten (konvex): Schnitt der Halbebenen */
      float xl = -1e30f, xr = 1e30f;
      for (int e = 0; e < 3; e++) {
        int a = e, b = (e + 1) % 3;
        float ex = t->x[b] - t->x[a], ey = t->y[b] - t->y[a];
        /* Punkt liegt innen, wenn sign(det) * (ex*(py-ya) - ey*(px-xa)) >= 0 */
        float s = det > 0 ? 1.0f : -1.0f;
        float c = s * (ex * (py - t->y[a]) + ey * t->x[a]);     /* c - s*ey*px >= 0 */
        float k2 = s * ey;
        if (fabsf(k2) < 1e-12f) { if (c < 0) { xl = 1e30f; xr = -1e30f; } continue; }
        float xb = c / k2;                                      /* px <= xb (k2>0) bzw. px >= xb (k2<0) */
        if (k2 > 0) { if (xb < xr) xr = xb; } else { if (xb > xl) xl = xb; }
      }
      int xs = imax(minx, (int)ceilf(xl - 0.5f)), xe = imin(maxx, (int)ceilf(xr - 0.5f) - 1);
      float *dst = &r->sm[(size_t)y * S];
      float z = t->z[0] + zx * (xs + 0.5f - t->x[0]) + zy * (py - t->y[0]);
      for (int x = xs; x <= xe; x++, z += zx) if (z > dst[x]) dst[x] = z;
    }
  }
}

static void shadow_pass(ts_renderer *r, const ts_scene *sc) {
  fctx *fc = &r->fc;
  const int S = 1024;
  if (r->smS != S) { free(r->sm); r->sm = ts_xmalloc((size_t)S * S * sizeof(float)); r->smS = S; }
  float R = sc->shadow_radius;
  vec3 L = v3_norm(sc->light.dir);
  vec3 up = fabsf(L.y) > 0.95f ? v3(1, 0, 0) : v3(0, 1, 0);
  vec3 Lr = v3_norm(v3_cross(up, L)), Lu = v3_cross(L, Lr);
  float k = S / (2.0f * R), texel = 1.0f / k;
  vec3 cen = sc->shadow_center;
  float cx = floorf(v3_dot(cen, Lr) / texel) * texel, cy = floorf(v3_dot(cen, Lu) / texel) * texel, cz = v3_dot(cen, L);
  cen = v3_add(v3_add(v3_scale(Lr, cx), v3_scale(Lu, cy)), v3_scale(L, cz));
  r->nstris = 0;
  for (int ii = 0; ii < sc->ninstances; ii++) {
    const ts_instance *in = &sc->instances[ii];
    if (!(in->flags & TS_INST_VISIBLE) || (in->flags & (TS_INST_UNLIT | TS_INST_BLEND | TS_INST_NO_SHADOW))) continue;
    if (in->mesh < 0 || in->mesh >= r->nmeshes || !r->meshes[in->mesh].valid) continue;
    const fx_mesh *m = &r->meshes[in->mesh];
    mat4 model = in->transform;
    if (in->path) model = m4_mul(ts_path_eval(in->path, sc->time + in->time_offset), model);
    float bx0 = 1e9f, bx1 = -1e9f, by0 = 1e9f, by1 = -1e9f;
    for (int q = 0; q < 8; q++) {
      vec3 cr = v3((q & 1) ? m->bmax.x : m->bmin.x, (q & 2) ? m->bmax.y : m->bmin.y, (q & 4) ? m->bmax.z : m->bmin.z);
      vec3 d = v3_sub(m4_point(model, cr), cen);
      float lx = v3_dot(d, Lr), ly = v3_dot(d, Lu);
      bx0 = fminf(bx0, lx); bx1 = fmaxf(bx1, lx); by0 = fminf(by0, ly); by1 = fmaxf(by1, ly);
    }
    if (bx1 < -R || bx0 > R || by1 < -R || by0 > R) continue;
    if ((size_t)m->nverts * 3 > r->capshtmp) { r->capshtmp = (size_t)m->nverts * 3 * 2; r->shtmp = ts_xrealloc(r->shtmp, r->capshtmp * sizeof(float)); }
    for (uint32_t v = 0; v < m->nverts; v++) {
      vec3 d = v3_sub(m4_point(model, m->verts[v].pos), cen);
      r->shtmp[v * 3] = (v3_dot(d, Lr) + R) * k; r->shtmp[v * 3 + 1] = (v3_dot(d, Lu) + R) * k; r->shtmp[v * 3 + 2] = v3_dot(d, L);
    }
    for (uint32_t t = 0; t + 2 < m->nidx; t += 3) {
      uint32_t id[3] = {m->idx[t], m->idx[t + 1], m->idx[t + 2]};
      if (id[0] >= m->nverts || id[1] >= m->nverts || id[2] >= m->nverts) continue;
      const float *a = &r->shtmp[id[0] * 3], *b = &r->shtmp[id[1] * 3], *c = &r->shtmp[id[2] * 3];
      float miny = fminf(a[1], fminf(b[1], c[1])), maxy = fmaxf(a[1], fmaxf(b[1], c[1]));
      float minx = fminf(a[0], fminf(b[0], c[0])), maxx = fmaxf(a[0], fmaxf(b[0], c[0]));
      if (maxy < 0 || miny >= S || maxx < 0 || minx >= S) continue;
      if (r->nstris == r->capstris) { r->capstris = r->capstris ? r->capstris * 2 : 16384; r->stris = ts_xrealloc(r->stris, r->capstris * sizeof(stri_t)); }
      stri_t *o = &r->stris[r->nstris++];
      const float *p[3] = {a, b, c};
      for (int q = 0; q < 3; q++) { o->x[q] = p[q][0]; o->y[q] = p[q][1]; o->z[q] = p[q][2]; }
      o->miny = (int)floorf(fmaxf(miny, 0)); o->maxy = (int)ceilf(fminf(maxy, (float)S - 1));
    }
  }
  const int nb = S / SM_BAND;
  memset(r->sbin_start, 0, sizeof r->sbin_start);
  size_t total = 0;
  for (size_t i = 0; i < r->nstris; i++) { int b0 = r->stris[i].miny / SM_BAND, b1 = r->stris[i].maxy / SM_BAND; for (int b = b0; b <= b1; b++) r->sbin_start[b + 1]++; total += (size_t)(b1 - b0 + 1); }
  for (int b = 0; b < nb; b++) r->sbin_start[b + 1] += r->sbin_start[b];
  if (total > r->cap_sbin) { r->cap_sbin = total * 2 + 1024; r->sbin_idx = ts_xrealloc(r->sbin_idx, r->cap_sbin * sizeof(uint32_t)); }
  uint32_t fill[258];
  for (int b = 0; b < nb; b++) fill[b] = r->sbin_start[b];
  for (size_t i = 0; i < r->nstris; i++) { int b0 = r->stris[i].miny / SM_BAND, b1 = r->stris[i].maxy / SM_BAND; for (int b = b0; b <= b1; b++) r->sbin_idx[fill[b]++] = (uint32_t)i; }
  sm_job sj = {r, S};
  ts_pool_run(r->pool, nb, sm_band, &sj);
  fc->shadow = 1; fc->sc = cen; fc->slr = Lr; fc->slu = Lu; fc->sld = L; fc->sR = R; fc->sk = k; fc->sS = S; fc->sm = r->sm;
}

/* ====================================================================== */
/* Tile-Rasterizer                                                        */
/* ====================================================================== */

static float g_rcp[65];

/* Schatten: Anteil beleuchtet (0..1), bilineare 2x2-PCF mit Nearest-Texeln */
static inline float shadow_lookup(const fctx *fc, float lx, float ly, float ld, float bias) {
  float m = fmaxf(fabsf(lx), fabsf(ly)) / fc->sR;
  if (m >= 1.0f) return 1.0f;
  float fx = (lx + fc->sR) * fc->sk - 0.5f, fy = (ly + fc->sR) * fc->sk - 0.5f;
  int ix = (int)floorf(fx), iy = (int)floorf(fy);
  float ax = fx - ix, ay = fy - iy;
  const int S = fc->sS;
  if (ix < 0 || iy < 0 || ix >= S - 1 || iy >= S - 1) return 1.0f;
  const float *p = &fc->sm[(size_t)iy * S + ix];
  float zt = ld + bias;
  float a = zt >= p[0] ? 1.0f : 0.0f, b = zt >= p[1] ? 1.0f : 0.0f, c = zt >= p[S] ? 1.0f : 0.0f, d = zt >= p[S + 1] ? 1.0f : 0.0f;
  float lit = (a * (1 - ax) + b * ax) * (1 - ay) + (c * (1 - ax) + d * ax) * ay;
  float fade = ts_clampf((m - 0.8f) * 5.0f, 0.0f, 1.0f);
  return lit + (1.0f - lit) * fade;
}

typedef struct { float u, v, lr, lg, lb, f, inv; } ep_t;

#define BASE(i) (t->pl[i][0] + t->pl[i][2] * dy + t->pl[i][1] * ox)

/* Schattiertes Span (Textur/Flat, Nebel, Schatten, Blend) -- als Template per Konstanten */
static inline __attribute__((always_inline))
void span_shaded(const rtri *t, const fctx *fc, int y, int xs, int xe, float *zb, uint32_t *fb,
                 const int TEX, const int FOG, const int SHADOW, const int BLEND, const int SEG) {
  const float dy = (y + 0.5f) - t->y0, ox = 0.5f - t->x0;
  const float bi = BASE(A_IW), ai = t->pl[A_IW][1];
  const float az = t->pl[A_Z][1];
  float bu = 0, bv = 0, au = 0, av = 0, aiy = 0, auy = 0, avy = 0;
  float tw = 1, th = 1;
  const fx_tex *tex = t->tex;
  if (TEX) {
    bu = BASE(A_UW); bv = BASE(A_VW); au = t->pl[A_UW][1]; av = t->pl[A_VW][1];
    aiy = t->pl[A_IW][2]; auy = t->pl[A_UW][2]; avy = t->pl[A_VW][2];
    tw = (float)tex->lv[0].w; th = (float)tex->lv[0].h;
  }
  const float brr = BASE(A_R), brg = BASE(A_G), brb = BASE(A_B);
  const float ar = t->pl[A_R][1], ag = t->pl[A_G][1], ab = t->pl[A_B][1];
  float bk = 0, ak = 0, blx = 0, bly = 0, bld = 0, alx = 0, aly = 0, ald = 0;
  if (SHADOW) {
    bk = BASE(A_K); ak = t->pl[A_K][1];
    blx = BASE(A_LX); bly = BASE(A_LY); bld = BASE(A_LD);
    alx = t->pl[A_LX][1]; aly = t->pl[A_LY][1]; ald = t->pl[A_LD][1];
  }
  const float SC = TEX ? 65536.0f : 255.0f * 65536.0f;
  const float bz = BASE(A_Z);
  float z = bz + az * (float)xs;
  const int fr = fc->fog_rgb[0], fg = fc->fog_rgb[1], fbl = fc->fog_rgb[2];
  const int A256 = (int)(ts_clampf(t->alpha, 0.0f, 1.0f) * 256.0f);

#define EVAL(XV, E) do { \
    float xf_ = (float)(XV); \
    float iw_ = bi + ai * xf_; float inv_ = iw_ > 1e-12f ? 1.0f / iw_ : 0.0f; \
    (E).inv = inv_; \
    if (TEX) { (E).u = (bu + au * xf_) * inv_; (E).v = (bv + av * xf_) * inv_; } \
    float lr_ = brr + ar * xf_, lg_ = brg + ag * xf_, lb_ = brb + ab * xf_; \
    if (SHADOW) { \
      float s_ = shadow_lookup(fc, (blx + alx * xf_) * inv_, (bly + aly * xf_) * inv_, (bld + ald * xf_) * inv_, t->bias); \
      float k_ = ts_clampf(bk + ak * xf_, 0.0f, 1.0f); float m_ = k_ + (1.0f - k_) * s_; \
      lr_ *= m_; lg_ *= m_; lb_ *= m_; \
    } \
    lr_ = lr_ < 0 ? 0 : (lr_ > 2.99f ? 2.99f : lr_); lg_ = lg_ < 0 ? 0 : (lg_ > 2.99f ? 2.99f : lg_); lb_ = lb_ < 0 ? 0 : (lb_ > 2.99f ? 2.99f : lb_); \
    (E).lr = lr_; (E).lg = lg_; (E).lb = lb_; \
    if (FOG) (E).f = (1.0f - expf(-fc->fog_density * inv_)) * 65536.0f; \
  } while (0)

  ep_t e0, e1;
  EVAL(xs, e0);
  int x = xs;
  while (x < xe) {
    int n = xe - x; if (n > SEG) n = SEG;
    EVAL(x + n, e1);
    const float rn = g_rcp[n];
    int lr = (int)(e0.lr * SC), lg = (int)(e0.lg * SC), lb = (int)(e0.lb * SC);
    int dlr = (int)((e1.lr - e0.lr) * SC * rn), dlg = (int)((e1.lg - e0.lg) * SC * rn), dlb = (int)((e1.lb - e0.lb) * SC * rn);
    int f16 = 0, df = 0;
    if (FOG) { f16 = (int)e0.f; df = (int)((e1.f - e0.f) * rn); }
    if (TEX) {
      /* Mip-Level aus den analytischen Gradienten am Segmentanfang */
      float dudx = (au - e0.u * ai) * e0.inv, dvdx = (av - e0.v * ai) * e0.inv;
      float dudy = (auy - e0.u * aiy) * e0.inv, dvdy = (avy - e0.v * aiy) * e0.inv;
      float rx2 = dudx * dudx * tw * tw + dvdx * dvdx * th * th, ry2 = dudy * dudy * tw * tw + dvdy * dvdy * th * th;
      float rho2 = rx2 > ry2 ? rx2 : ry2;
      uint32_t bits; memcpy(&bits, &rho2, 4);
      int e = (int)((bits >> 23) & 255) - 127;
      int lod = e <= 0 ? 0 : ((e + 1) >> 1);
      if (lod >= tex->nlevels) lod = tex->nlevels - 1;
      const fx_level *L = &tex->lv[lod];
      const float su = (float)L->w * 65536.0f, sv = (float)L->h * 65536.0f;
      int u = (int)((e0.u - floorf(e0.u)) * su), v = (int)((e0.v - floorf(e0.v)) * sv);
      float fdu = (e1.u - e0.u) * su * rn, fdv = (e1.v - e0.v) * sv * rn;
      if (fdu > 2.0e8f) fdu = 2.0e8f; else if (fdu < -2.0e8f) fdu = -2.0e8f;
      if (fdv > 2.0e8f) fdv = 2.0e8f; else if (fdv < -2.0e8f) fdv = -2.0e8f;
      const int du = (int)fdu, dv = (int)fdv;
      const uint32_t *px = L->px; const int wm = L->wmask, hm = L->hmask, lw = L->lw;
      if (BLEND) {
        for (int i = 0; i < n; i++) {
          if (z < zb[i]) {
            uint32_t tx = px[(((v >> 16) & hm) << lw) | ((u >> 16) & wm)];
            int sr = ((int)(tx & 255) * (lr >> 8)) >> 8, sg = ((int)((tx >> 8) & 255) * (lg >> 8)) >> 8, sb = ((int)((tx >> 16) & 255) * (lb >> 8)) >> 8;
            if (FOG) { sr += ((fr - sr) * f16) >> 16; sg += ((fg - sg) * f16) >> 16; sb += ((fbl - sb) * f16) >> 16; }
            int a = (A256 * (int)(tx & 255)) >> 8;
            uint32_t d0 = fb[i]; int dr = (int)(d0 & 1023), dg = (int)((d0 >> 10) & 1023), db = (int)((d0 >> 20) & 1023);
            dr += ((sr - dr) * a) >> 8; dg += ((sg - dg) * a) >> 8; db += ((sb - db) * a) >> 8;
            fb[i] = (uint32_t)dr | ((uint32_t)dg << 10) | ((uint32_t)db << 20);
          }
          z += az; u += du; v += dv; lr += dlr; lg += dlg; lb += dlb; if (FOG) f16 += df;
        }
      } else {
        for (int i = 0; i < n; i++) {
          if (z < zb[i]) {
            zb[i] = z;
            uint32_t tx = px[(((v >> 16) & hm) << lw) | ((u >> 16) & wm)];
            int sr = ((int)(tx & 255) * (lr >> 8)) >> 8, sg = ((int)((tx >> 8) & 255) * (lg >> 8)) >> 8, sb = ((int)((tx >> 16) & 255) * (lb >> 8)) >> 8;
            if (FOG) { sr += ((fr - sr) * f16) >> 16; sg += ((fg - sg) * f16) >> 16; sb += ((fbl - sb) * f16) >> 16; }
            fb[i] = (uint32_t)sr | ((uint32_t)sg << 10) | ((uint32_t)sb << 20);
          }
          z += az; u += du; v += dv; lr += dlr; lg += dlg; lb += dlb; if (FOG) f16 += df;
        }
      }
    } else {
      if (BLEND) {
        for (int i = 0; i < n; i++) {
          if (z < zb[i]) {
            int sr = lr >> 16, sg = lg >> 16, sb = lb >> 16;
            if (FOG) { sr += ((fr - sr) * f16) >> 16; sg += ((fg - sg) * f16) >> 16; sb += ((fbl - sb) * f16) >> 16; }
            uint32_t d0 = fb[i]; int dr = (int)(d0 & 1023), dg = (int)((d0 >> 10) & 1023), db = (int)((d0 >> 20) & 1023);
            dr += ((sr - dr) * A256) >> 8; dg += ((sg - dg) * A256) >> 8; db += ((sb - db) * A256) >> 8;
            fb[i] = (uint32_t)dr | ((uint32_t)dg << 10) | ((uint32_t)db << 20);
          }
          z += az; lr += dlr; lg += dlg; lb += dlb; if (FOG) f16 += df;
        }
      } else {
        for (int i = 0; i < n; i++) {
          if (z < zb[i]) {
            zb[i] = z;
            int sr = lr >> 16, sg = lg >> 16, sb = lb >> 16;
            if (FOG) { sr += ((fr - sr) * f16) >> 16; sg += ((fg - sg) * f16) >> 16; sb += ((fbl - sb) * f16) >> 16; }
            fb[i] = (uint32_t)sr | ((uint32_t)sg << 10) | ((uint32_t)sb << 20);
          }
          z += az; lr += dlr; lg += dlg; lb += dlb; if (FOG) f16 += df;
        }
      }
    }
    fb += n; zb += n; x += n; e0 = e1;
  }
#undef EVAL
}

/* Z-Buffer-Ansicht: Grauwert je Segmentende exakt, dazwischen linear */
static void span_zbuf(const rtri *t, const fctx *fc, int y, int xs, int xe, float *zb, uint32_t *fb) {
  const float dy = (y + 0.5f) - t->y0, ox = 0.5f - t->x0;
  const float bz = BASE(A_Z), az = t->pl[A_Z][1], bi = BASE(A_IW), ai = t->pl[A_IW][1];
  const int height = (t->tflags & TF_HEIGHT) != 0;
  float bw = 0, aw = 0;
  if (height) { bw = BASE(A_LX); aw = t->pl[A_LX][1]; }
#define GRAY(XV, OUT) do { \
    float xf_ = (float)(XV); float iw_ = bi + ai * xf_; float inv_ = iw_ > 1e-12f ? 1.0f / iw_ : 0.0f; float val_; \
    if (height) val_ = ((bw + aw * xf_) * inv_ - fc->zmin_h) / (fc->zmax_h - fc->zmin_h); \
    else { float dist_ = fc->ortho ? -((bz + az * xf_) - fc->ob) / fc->oa : inv_; val_ = 1.0f - (dist_ - fc->zn) / (fc->zf - fc->zn); } \
    val_ = val_ < 0 ? 0 : (val_ > 1 ? 1 : val_); (OUT) = val_ * 255.0f * 65536.0f; } while (0)
  float g0, g1; GRAY(xs, g0);
  float z = bz + az * (float)xs;
  int x = xs;
  while (x < xe) {
    int n = imin(xe - x, 16);
    GRAY(x + n, g1);
    int g = (int)g0, dg = (int)((g1 - g0) * g_rcp[n]);
    for (int i = 0; i < n; i++) {
      if (z < zb[i]) { zb[i] = z; int q = g >> 16; fb[i] = (uint32_t)q | ((uint32_t)q << 10) | ((uint32_t)q << 20); }
      z += az; g += dg;
    }
    fb += n; zb += n; x += n; g0 = g1;
  }
#undef GRAY
}

typedef void (*span_fn)(const rtri *, const fctx *, int, int, int, float *, uint32_t *);
#define DEFSPAN(NAME, TEX, FOG, SH, BL) \
  static void NAME(const rtri *t, const fctx *fc, int y, int xs, int xe, float *zb, uint32_t *fb) { \
    span_shaded(t, fc, y, xs, xe, zb, fb, TEX, FOG, SH, BL, (SH) ? 8 : 16); }
DEFSPAN(sp_f000, 0, 0, 0, 0) DEFSPAN(sp_f100, 0, 1, 0, 0) DEFSPAN(sp_f010, 0, 0, 1, 0) DEFSPAN(sp_f110, 0, 1, 1, 0)
DEFSPAN(sp_t000, 1, 0, 0, 0) DEFSPAN(sp_t100, 1, 1, 0, 0) DEFSPAN(sp_t010, 1, 0, 1, 0) DEFSPAN(sp_t110, 1, 1, 1, 0)
DEFSPAN(sp_f001, 0, 0, 0, 1) DEFSPAN(sp_f101, 0, 1, 0, 1) DEFSPAN(sp_t001, 1, 0, 0, 1) DEFSPAN(sp_t101, 1, 1, 0, 1)
static void sp_zb(const rtri *t, const fctx *fc, int y, int xs, int xe, float *zb, uint32_t *fb) { span_zbuf(t, fc, y, xs, xe, zb, fb); }

static span_fn pick_span(const rtri *t) {
  if (t->kind == KIND_ZBUF) return sp_zb;
  int fog = (t->tflags & TF_FOG) != 0, sh = (t->tflags & TF_SHADOW) != 0, bl = (t->tflags & TF_BLEND) != 0;
  if (t->kind == KIND_TEX) {
    if (bl) return fog ? sp_t101 : sp_t001;
    return sh ? (fog ? sp_t110 : sp_t010) : (fog ? sp_t100 : sp_t000);
  }
  if (bl) return fog ? sp_f101 : sp_f001;
  return sh ? (fog ? sp_f110 : sp_f010) : (fog ? sp_f100 : sp_f000);
}

static void raster_tri_tile(ts_renderer *r, const rtri *t, int x0, int y0, int x1, int y1, float *zb) {
  const int ya = imax(t->yfirst, y0), yb = imin(t->ylast, y1 - 1);
  if (ya > yb || t->maxx < x0 || t->minx >= x1) return;
  const span_fn fn = pick_span(t);
  for (int y = ya; y <= yb; y++) {
    float yc = y + 0.5f;
    float xa = t->x0 + (yc - t->y0) * t->d02;
    float xb = yc < t->y1 ? t->x0 + (yc - t->y0) * t->d01 : t->x1 + (yc - t->y1) * t->d12;
    float xl = xa < xb ? xa : xb, xr = xa < xb ? xb : xa;
    int xs = (int)ceilf(xl - 0.5f), xe = (int)ceilf(xr - 0.5f);
    if (xs < x0) xs = x0;
    if (xe > x1) xe = x1;
    if (xs >= xe) continue;
    fn(t, &r->fc, y, xs, xe, zb + (y - y0) * TILE + (xs - x0), r->fb + (size_t)y * r->W + xs);
  }
}

static void raster_line_tile(ts_renderer *r, const rline *l, int x0, int y0, int x1, int y1, float *zb) {
  float dx = l->x1 - l->x0, dy = l->y1 - l->y0;
  float m = fabsf(dx) > fabsf(dy) ? fabsf(dx) : fabsf(dy);
  int steps = (int)ceilf(m); if (steps < 1) steps = 1;
  if (fmaxf(l->x0, l->x1) < x0 || fminf(l->x0, l->x1) >= x1 || fmaxf(l->y0, l->y1) < y0 || fminf(l->y0, l->y1) >= y1) return;
  for (int i = 0; i <= steps; i++) {
    float tt = (float)i / steps;
    int ix = (int)(l->x0 + dx * tt), iy = (int)(l->y0 + dy * tt);
    if (ix < x0 || iy < y0 || ix >= x1 || iy >= y1) continue;
    float z = l->z0 + (l->z1 - l->z0) * tt - 1e-4f;
    float *zp = &zb[(iy - y0) * TILE + (ix - x0)];
    if (z >= *zp) continue;
    float iw = l->iw0 + (l->iw1 - l->iw0) * tt;
    float dist = iw > 1e-9f ? 1.0f / iw : 1000.0f;
    float br = 0.25f + 0.75f / (1.0f + dist * 0.03f);
    *zp = z;
    r->fb[(size_t)iy * r->W + ix] = pack10((int)(0.55f * br * 255.0f), (int)(br * 255.0f), (int)(0.65f * br * 255.0f));
  }
}

static void tile_raster_job(void *ud, int job, int worker) {
  ts_renderer *r = (ts_renderer *)ud;
  const int tx = job % r->ntx, ty = job / r->ntx;
  const int x0 = tx * TILE, y0 = ty * TILE, x1 = imin(r->W, x0 + TILE), y1 = imin(r->H, y0 + TILE);
  float *zb = r->wdepth + (size_t)worker * TILE * TILE;
  const uint32_t bg = r->bg_packed;
  for (int y = y0; y < y1; y++) {
    uint32_t *row = r->fb + (size_t)y * r->W;
    for (int x = x0; x < x1; x++) row[x] = bg;
    float *zr = zb + (y - y0) * TILE;
    for (int x = 0; x < x1 - x0; x++) zr[x] = 2.0f;
  }
  for (uint32_t k = r->bin_start[job]; k < r->bin_start[job + 1]; k++) {
    uint32_t id = r->bin_idx[k];
    if (id & 0x80000000u) raster_line_tile(r, &r->lines[id & 0x7FFFFFFFu], x0, y0, x1, y1, zb);
    else raster_tri_tile(r, &r->tris[id], x0, y0, x1, y1, zb);
  }
}

/* Dreiecke/Linien in Tile-Listen einsortieren (stabil) */
static void bin_all(ts_renderer *r) {
  const int nt = r->ntx * r->nty;
  if (nt + 1 > r->cap_bins) { r->cap_bins = nt + 1; r->bin_start = ts_xrealloc(r->bin_start, (size_t)(nt + 1) * sizeof(uint32_t)); r->bin_fill = ts_xrealloc(r->bin_fill, (size_t)(nt + 1) * sizeof(uint32_t)); }
  memset(r->bin_start, 0, (size_t)(nt + 1) * sizeof(uint32_t));
  size_t total = 0;
  const float invT = 1.0f / TILE;
  for (int pass = 0; pass < 2; pass++) {
    if (pass == 1) {
      for (int b = 0; b < nt; b++) r->bin_start[b + 1] += r->bin_start[b];
      if (total > r->cap_bin) { r->cap_bin = total * 2 + 1024; r->bin_idx = ts_xrealloc(r->bin_idx, r->cap_bin * sizeof(uint32_t)); }
      memcpy(r->bin_fill, r->bin_start, (size_t)nt * sizeof(uint32_t));
    }
    for (size_t i = 0; i < r->ntris; i++) {
      const rtri *t = &r->tris[i];
      int ta = (int)(t->minx * invT), tb = (int)(t->maxx * invT), tc = (int)(t->yfirst * invT), td = (int)(t->ylast * invT);
      for (int ty = tc; ty <= td; ty++) for (int tx = ta; tx <= tb; tx++) {
        int b = ty * r->ntx + tx;
        if (pass == 0) { r->bin_start[b + 1]++; total++; } else r->bin_idx[r->bin_fill[b]++] = (uint32_t)i;
      }
    }
    for (size_t i = 0; i < r->nlines; i++) {
      const rline *l = &r->lines[i];
      int minx = (int)floorf(fminf(l->x0, l->x1)), maxx = (int)floorf(fmaxf(l->x0, l->x1)), miny = (int)floorf(fminf(l->y0, l->y1)), maxy = (int)floorf(fmaxf(l->y0, l->y1));
      if (maxx < 0 || maxy < 0 || minx >= r->W || miny >= r->H) continue;
      minx = imax(minx, 0); miny = imax(miny, 0); maxx = imin(maxx, r->W - 1); maxy = imin(maxy, r->H - 1);
      for (int ty = (int)(miny * invT); ty <= (int)(maxy * invT); ty++) for (int tx = (int)(minx * invT); tx <= (int)(maxx * invT); tx++) {
        int b = ty * r->ntx + tx;
        if (pass == 0) { r->bin_start[b + 1]++; total++; } else r->bin_idx[r->bin_fill[b]++] = (uint32_t)i | 0x80000000u;
      }
    }
  }
}

/* ====================================================================== */
/* Resolve: LUT (Exposure + Tonemap + sRGB), Dithering, Bit-Reduktion     */
/* ====================================================================== */

static float srgb_enc(float x) {
  x = ts_clampf(x, 0.0f, 1.0f);
  return x <= 0.0031308f ? 12.92f * x : 1.055f * powf(x, 1.0f / 2.4f) - 0.055f;
}
static float tonemap1(float x, int mode) {
  if (x < 0) x = 0;
  switch (mode) {
    case 0: return x > 1 ? 1 : x;
    case 1: return x / (1.0f + x);
    default: { float v = (x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f); return ts_clampf(v, 0.0f, 1.0f); }
  }
}

static const uint8_t bayer8[64] = {
   0, 32,  8, 40,  2, 34, 10, 42, 48, 16, 56, 24, 50, 18, 58, 26,
  12, 44,  4, 36, 14, 46,  6, 38, 60, 28, 52, 20, 62, 30, 54, 22,
   3, 35, 11, 43,  1, 33,  9, 41, 51, 19, 59, 27, 49, 17, 57, 25,
  15, 47,  7, 39, 13, 45,  5, 37, 63, 31, 55, 23, 61, 29, 53, 21 };

static void build_luts(ts_renderer *r, const ts_render_settings *s, int hdr, float exposure) {
  int bits = s->color_bits < 1 ? 1 : (s->color_bits > 8 ? 8 : s->color_bits);
  r->levels = (1 << bits) - 1;
  for (int i = 0; i < 1024; i++) {
    float v;
    if (hdr) { float lin = (float)i / 255.0f; lin *= lin; v = srgb_enc(tonemap1(lin * exposure, s->tonemap)); }
    else v = fminf((float)i, 255.0f) / 255.0f;
    int q = (int)(v * 65535.0f + 0.5f);
    r->lut16[i] = (uint16_t)q;
    r->lut8[i] = (uint8_t)((q + 128) >> 8 > 255 ? 255 : (q + 128) >> 8);
  }
  for (int q = 0; q <= r->levels; q++) r->expand[q] = (uint8_t)((q * 255 + r->levels / 2) / r->levels);
  r->use_fast8 = (bits == 8 && !s->dither);
}

static void tile_resolve_job(void *ud, int job, int worker) {
  (void)worker;
  ts_renderer *r = (ts_renderer *)ud;
  const int tx = job % r->ntx, ty = job / r->ntx;
  const int x0 = tx * TILE, y0 = ty * TILE, x1 = imin(r->W, x0 + TILE), y1 = imin(r->H, y0 + TILE);
  const uint16_t *lut16 = r->lut16; const uint8_t *lut8 = r->lut8, *ex = r->expand;
  const uint32_t lv = (uint32_t)r->levels;
  const int dither = r->rs->dither;
  for (int y = y0; y < y1; y++) {
    const uint32_t *src = r->fb + (size_t)y * r->W;
    uint32_t *dst = r->out + (size_t)y * r->W;
    if (r->use_fast8) {
      for (int x = x0; x < x1; x++) {
        uint32_t p = src[x];
        dst[x] = 0xFF000000u | ((uint32_t)lut8[p & 1023] << 16) | ((uint32_t)lut8[(p >> 10) & 1023] << 8) | lut8[(p >> 20) & 1023];
      }
    } else {
      const uint8_t *brow = &bayer8[(y & 7) * 8];
      for (int x = x0; x < x1; x++) {
        uint32_t p = src[x];
        uint32_t thr = dither ? (uint32_t)brow[x & 7] * 1024u + 512u : 32768u;
        uint32_t qr = ((uint32_t)lut16[p & 1023] * lv + thr) >> 16;
        uint32_t qg = ((uint32_t)lut16[(p >> 10) & 1023] * lv + thr) >> 16;
        uint32_t qb = ((uint32_t)lut16[(p >> 20) & 1023] * lv + thr) >> 16;
        dst[x] = 0xFF000000u | ((uint32_t)ex[qr] << 16) | ((uint32_t)ex[qg] << 8) | ex[qb];
      }
    }
  }
}

/* mittlere Helligkeit (geometrisches Mittel) aus Subsampling */
static float measure_luminance(ts_renderer *r) {
  double sum = 0; int cnt = 0;
  for (int y = 3; y < r->H; y += 8) {
    const uint32_t *row = r->fb + (size_t)y * r->W;
    for (int x = 3; x < r->W; x += 8) {
      uint32_t p = row[x];
      float lum = 0.2126f * r->lin[p & 1023] + 0.7152f * r->lin[(p >> 10) & 1023] + 0.0722f * r->lin[(p >> 20) & 1023];
      sum += logf(lum + 1e-4f); cnt++;
    }
  }
  return cnt ? expf((float)(sum / cnt)) : 0.18f;
}

/* ====================================================================== */
/* UI-Overlay (nach dem Resolve, direkt in die Ausgabe)                   */
/* ====================================================================== */

static inline void ui_blend(ts_renderer *r, int x, int y, float cr, float cg, float cb, float a) {
  if (x < 0 || y < 0 || x >= r->W || y >= r->H) return;
  uint32_t *p = &r->out[(size_t)y * r->W + x];
  uint32_t d = *p;
  float dr = (float)((d >> 16) & 255), dg = (float)((d >> 8) & 255), db = (float)(d & 255);
  uint32_t R = (uint32_t)(dr + (cr * 255.0f - dr) * a + 0.5f), G = (uint32_t)(dg + (cg * 255.0f - dg) * a + 0.5f), B = (uint32_t)(db + (cb * 255.0f - db) * a + 0.5f);
  *p = 0xFF000000u | (R << 16) | (G << 8) | B;
}
static void ui_text(ts_renderer *r, const ts_ui_cmd *c, int ox, int oy, float cr, float cg, float cb, float a) {
  int sc = c->scale > 0 ? c->scale : 1;
  int x = (int)c->x + ox, y = (int)c->y + oy, cx = x;
  for (const char *s = c->text; s && *s; s++) {
    if (*s == '\n') { cx = x; y += TS_FONT_H * sc; continue; }
    int ch = (unsigned char)*s; if (ch < 32 || ch > 126) ch = '?';
    const unsigned char *g = ts_font[ch - 32];
    for (int row = 0; row < TS_FONT_H; row++)
      for (int col = 0; col < TS_FONT_W; col++)
        if (g[row] & (1 << (TS_FONT_W - 1 - col)))
          for (int dy = 0; dy < sc; dy++) for (int dx = 0; dx < sc; dx++) ui_blend(r, cx + col * sc + dx, y + row * sc + dy, cr, cg, cb, a);
    cx += TS_FONT_W * sc;
  }
}
static void draw_ui(ts_renderer *r, const ts_ui_cmd *ui, int n) {
  for (int i = 0; i < n; i++) {
    const ts_ui_cmd *c = &ui[i];
    if (c->type == TS_UI_RECT) {
      int x0 = imax(0, (int)c->x), y0 = imax(0, (int)c->y), x1 = imin(r->W, (int)(c->x + c->w)), y1 = imin(r->H, (int)(c->y + c->h));
      for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++) ui_blend(r, x, y, c->r, c->g, c->b, c->a);
    } else {
      int sc = c->scale > 0 ? c->scale : 1;
      ui_text(r, c, sc, sc, 0, 0, 0, c->a * 0.8f);
      ui_text(r, c, 0, 0, c->r, c->g, c->b, c->a);
    }
  }
}

/* ====================================================================== */
/* Backend                                                                */
/* ====================================================================== */

static void alloc_buffers(ts_renderer *r, int w, int h) {
  free(r->fb); free(r->out);
  r->W = w; r->H = h; r->ntx = (w + TILE - 1) / TILE; r->nty = (h + TILE - 1) / TILE;
  r->fb = ts_xmalloc((size_t)w * h * sizeof(uint32_t));
  r->out = ts_xcalloc((size_t)w * h, sizeof(uint32_t));
  if (r->sdl_tex) SDL_DestroyTexture(r->sdl_tex);
  r->sdl_tex = SDL_CreateTexture(r->sdl, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, w, h);
  if (!r->sdl_tex) fprintf(stderr, "SDL_CreateTexture: %s\n", SDL_GetError());
}

static ts_renderer *fx_create(void *win, int w, int h) {
  ts_renderer *r = ts_xcalloc(1, sizeof *r);
  r->win = (SDL_Window *)win;
  SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0");
  r->sdl = SDL_CreateRenderer(r->win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
  if (!r->sdl) r->sdl = SDL_CreateRenderer(r->win, -1, SDL_RENDERER_ACCELERATED);
  if (!r->sdl) r->sdl = SDL_CreateRenderer(r->win, -1, SDL_RENDERER_SOFTWARE);
  if (!r->sdl) { fprintf(stderr, "SDL_CreateRenderer: %s\n", SDL_GetError()); free(r); return NULL; }
  r->wdepth = ts_xmalloc((size_t)MAX_WORKERS * TILE * TILE * sizeof(float));
  for (int i = 1; i <= 64; i++) g_rcp[i] = 1.0f / (float)i;
  for (int i = 0; i < 1024; i++) { float l = (float)i / 255.0f; r->lin[i] = l * l; }
  alloc_buffers(r, w < 1 ? 1 : w, h < 1 ? 1 : h);
  return r;
}

static void fx_destroy(ts_renderer *r) {
  if (!r) return;
  for (int i = 0; i < r->nmeshes; i++) if (r->meshes[i].valid) { free(r->meshes[i].verts); free(r->meshes[i].idx); }
  for (int i = 0; i < r->ntexs; i++) if (r->texs[i].valid) for (int l = 0; l < r->texs[i].nlevels; l++) free(r->texs[i].lv[l].px);
  free(r->meshes); free(r->texs); free(r->av); free(r->tris); free(r->lines); free(r->ctxs);
  free(r->bin_idx); free(r->bin_start); free(r->bin_fill); free(r->sm); free(r->stris); free(r->sbin_idx); free(r->shtmp);
  ts_pool_destroy(r->pool);
  free(r->fb); free(r->out); free(r->wdepth);
  if (r->sdl_tex) SDL_DestroyTexture(r->sdl_tex);
  if (r->sdl) SDL_DestroyRenderer(r->sdl);
  free(r);
}

static void fx_resize(ts_renderer *r, int w, int h) {
  if (w < 1) w = 1;
  if (h < 1) h = 1;
  if (w == r->W && h == r->H) return;
  alloc_buffers(r, w, h);
}

static void fx_stats(ts_renderer *r, int *tin, int *tdr, float *ex) {
  if (tin) *tin = r->st_in;
  if (tdr) *tdr = r->st_drawn;
  if (ex) *ex = r->exposure;
}

static inline uint32_t pack_f(float x) { int v = (int)(fsqrt(x) * 255.0f + 0.5f); return v > 1023 ? 1023 : (uint32_t)v; }

static void fx_render(ts_renderer *r, const ts_scene *scene, const ts_render_settings *s) {
  const int W = r->W, H = r->H;
  const double pf = 1000.0 / (double)SDL_GetPerformanceFrequency();
  double t0 = (double)SDL_GetPerformanceCounter();
  r->rs = s;

  int want = s->threads <= 0 ? ts_pool_auto_threads() : (s->threads > MAX_WORKERS ? MAX_WORKERS : s->threads);
  if (!r->pool || r->nthreads_req != want) { ts_pool_destroy(r->pool); r->pool = ts_pool_create(want); r->nthreads_req = want; }

  fctx *fc = &r->fc; memset(fc, 0, sizeof *fc);
  fc->W = W; fc->H = H; fc->view = s->view_mode; fc->hdr = (s->view_mode == TS_VIEW_TEXTURED);
  const mat4 *P = &scene->camera.proj;
  fc->ortho = (M4(*P, 3, 3) != 0.0f); fc->oa = M4(*P, 2, 2); fc->ob = M4(*P, 2, 3);
  fc->znear = scene->camera.znear;
  fc->ldir = v3_norm(scene->light.dir);
  build_light_tables(fc, &scene->light);
  fc->fog_density = fc->hdr ? scene->fog_density : 0.0f;
  fc->fog_rgb[0] = (int)pack_f(scene->fog_color.x); fc->fog_rgb[1] = (int)pack_f(scene->fog_color.y); fc->fog_rgb[2] = (int)pack_f(scene->fog_color.z);
  fc->zn = s->zbuf_near_far[0]; fc->zf = s->zbuf_near_far[1]; fc->zheight = s->zbuf_height_mode; fc->zmin_h = s->zbuf_min_h; fc->zmax_h = s->zbuf_max_h;

  switch (s->view_mode) {
    case TS_VIEW_TEXTURED: r->bg_packed = pack_f(scene->light.sky_color.x) | (pack_f(scene->light.sky_color.y) << 10) | (pack_f(scene->light.sky_color.z) << 20); break;
    case TS_VIEW_WIREFRAME: r->bg_packed = pack10(3, 3, 5); break;
    case TS_VIEW_ZBUFFER: r->bg_packed = 0; break;
    default: r->bg_packed = pack10(20, 20, 20);
  }

  r->st_in = r->st_drawn = 0; r->nav = 0; r->ntris = 0; r->nlines = 0; r->nctx = 0;
  if (s->shadows && fc->hdr && scene->shadow_radius > 1.0f && !fc->ortho) shadow_pass(r, scene);
  double t1 = (double)SDL_GetPerformanceCounter();

  for (int pass = 0; pass < 2; pass++)
    for (int ii = 0; ii < scene->ninstances; ii++) {
      const ts_instance *in = &scene->instances[ii];
      if (!(in->flags & TS_INST_VISIBLE)) continue;
      if (((in->flags & TS_INST_BLEND) != 0) != (pass == 1)) continue;
      if (in->mesh < 0 || in->mesh >= r->nmeshes || !r->meshes[in->mesh].valid) continue;
      geo_instance(r, scene, in);
    }
  double t2 = (double)SDL_GetPerformanceCounter();
  bin_all(r);
  const int nt = r->ntx * r->nty;
  ts_pool_run(r->pool, nt, tile_raster_job, r);
  double t3 = (double)SDL_GetPerformanceCounter();

  /* Exposure */
  float ex = 1.0f;
  if (fc->hdr) {
    if (s->auto_exposure) {
      float avg = measure_luminance(r);
      float wanted = ts_clampf(s->exposure_target / fmaxf(avg, 1e-4f), 0.03f, 30.0f);
      if (!r->exposure_init) { r->exposure = wanted; r->exposure_init = 1; }
      else r->exposure += (wanted - r->exposure) * (1.0f - expf(-s->exposure_speed * scene->dt));
    } else { r->exposure = s->exposure; r->exposure_init = 1; }
    ex = r->exposure;
  }
  build_luts(r, s, fc->hdr, ex);
  ts_pool_run(r->pool, nt, tile_resolve_job, r);
  draw_ui(r, scene->ui, scene->nui);
  double t4 = (double)SDL_GetPerformanceCounter();

  SDL_UpdateTexture(r->sdl_tex, NULL, r->out, W * (int)sizeof(uint32_t));
  SDL_RenderClear(r->sdl);
  SDL_RenderCopy(r->sdl, r->sdl_tex, NULL, NULL);
  SDL_RenderPresent(r->sdl);
  if (getenv("TS_PROF")) fprintf(stderr, "fast: shadow %.1f  geo %.1f  raster %.1f  resolve+ui %.1f ms  tris %zu\n", (t1 - t0) * pf, (t2 - t1) * pf, (t3 - t2) * pf, (t4 - t3) * pf, r->ntris);
}

static int fx_screenshot(ts_renderer *r, const char *path) {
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

const ts_backend ts_backend_software_fast = {
  "software_fast", 0,
  fx_create, fx_destroy, fx_resize,
  fx_mesh_create, fx_mesh_destroy,
  fx_texture_create, fx_texture_destroy,
  fx_render, fx_stats, fx_screenshot
};

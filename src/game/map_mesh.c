/* map_mesh.c - baut aus der Karte statische Meshes (Chunks x Materialien) fuer den Renderer */
#include <stdlib.h>
#include <string.h>
#include "game/map.h"
#include "render/meshgen.h"
#include "core/util.h"

#define CHUNK_SIZE 128.0f

enum {
  M_ASPHALT_2W, M_ASPHALT_1W, M_ROAD_GRAVEL, M_ROAD_DIRT, M_SHOULDER,
  M_GRASS, M_FOREST, M_DIRT, M_GRAVEL, M_MARK_W, M_MARK_Y, M_TREES, M_BUILD, M_COUNT
};
static const float mat_uv_scale[M_COUNT] = {1, 1, 1, 1, 1, 0.2f, 0.2f, 0.25f, 0.25f, 1, 1, 1, 1};

typedef struct {
  int cx, cz;
  ts_meshbuf mb[M_COUNT];
} chunk_t;

typedef struct { chunk_t *c; int n, cap; } chunk_set;

static chunk_t *get_chunk(chunk_set *s, float x, float z) {
  int cx = (int)floorf(x / CHUNK_SIZE), cz = (int)floorf(z / CHUNK_SIZE);
  for (int i = 0; i < s->n; i++) if (s->c[i].cx == cx && s->c[i].cz == cz) return &s->c[i];
  chunk_t c; memset(&c, 0, sizeof c); c.cx = cx; c.cz = cz;
  for (int k = 0; k < M_COUNT; k++) mb_init(&c.mb[k]);
  TS_ARR_PUSH(s->c, s->n, s->cap, c);
  return &s->c[s->n - 1];
}

/* ---------------- Texturen ---------------- */

static float *make_tex(int kind, int size) {
  float *t = ts_xmalloc((size_t)size * size * 3 * sizeof(float));
  ts_rng rng; ts_rng_seed(&rng, 777u + (uint32_t)kind * 131u);
  vec3 base; float amt;
  switch (kind) {
    case M_ASPHALT_2W: case M_ASPHALT_1W: base = v3(0.09f, 0.09f, 0.095f); amt = 0.25f; break;
    case M_ROAD_GRAVEL: base = v3(0.30f, 0.27f, 0.22f); amt = 0.35f; break;
    case M_ROAD_DIRT:   base = v3(0.22f, 0.15f, 0.09f); amt = 0.30f; break;
    case M_SHOULDER:    base = v3(0.28f, 0.25f, 0.20f); amt = 0.30f; break;
    case M_GRASS:       base = v3(0.10f, 0.22f, 0.05f); amt = 0.25f; break;
    case M_FOREST:      base = v3(0.06f, 0.11f, 0.04f); amt = 0.30f; break;
    case M_DIRT:        base = v3(0.20f, 0.14f, 0.08f); amt = 0.30f; break;
    case M_MARK_W:      base = v3(0.72f, 0.72f, 0.70f); amt = 0.06f; break;
    case M_MARK_Y:      base = v3(0.72f, 0.58f, 0.10f); amt = 0.06f; break;
    default:            base = v3(0.33f, 0.31f, 0.27f); amt = 0.30f; break;
  }
  for (int y = 0; y < size; y++)
    for (int x = 0; x < size; x++) {
      float u = (x + 0.5f) / size;
      float n = 1.0f + (ts_rng_float(&rng) - 0.5f) * 2.0f * amt;
      vec3 c = v3_scale(base, n);
      if (kind == M_ROAD_GRAVEL || kind == M_ROAD_DIRT) {
        if (fabsf(u - 0.3f) < 0.08f || fabsf(u - 0.7f) < 0.08f) c = v3_scale(c, 0.8f);
      }
      float *p = &t[((size_t)y * size + x) * 3];
      p[0] = c.x; p[1] = c.y; p[2] = c.z;
    }
  return t;
}

/* ---------------- Strassen ---------------- */

/* Stuetzstellen entlang der Strasse (fuer Markierungen) */
typedef struct { vec3 c, rr; float s; } road_sample;

static void sample_at(const road_sample *sm, int n, float s, vec3 *c, vec3 *rr) {
  int i = 0;
  while (i + 2 < n && sm[i + 1].s < s) i++;
  float span = sm[i + 1].s - sm[i].s;
  float f = span > 1e-6f ? ts_clampf((s - sm[i].s) / span, 0, 1) : 0;
  *c = v3_lerp(sm[i].c, sm[i + 1].c, f);
  *rr = v3_norm(v3_lerp(sm[i].rr, sm[i + 1].rr, f));
}

/* Streifen [sa,sb] bei seitlichem Abstand d (positiv = rechts), Breite w */
static void mark_strip(chunk_set *cs, const road_sample *sm, int n, float sa, float sb, float d, float w, int mat) {
  vec3 ca, ra, cb, rb;
  sample_at(sm, n, sa, &ca, &ra); sample_at(sm, n, sb, &cb, &rb);
  vec3 up = v3(0, 1, 0);
  vec3 mid = v3_scale(v3_add(ca, cb), 0.5f);
  chunk_t *ch = get_chunk(cs, mid.x, mid.z);
  ts_meshbuf *mb = &ch->mb[mat];
  const float Y = 0.035f;
  vec3 aL = v3_madd(ca, ra, d - w * 0.5f), aR = v3_madd(ca, ra, d + w * 0.5f);
  vec3 bL = v3_madd(cb, rb, d - w * 0.5f), bR = v3_madd(cb, rb, d + w * 0.5f);
  aL.y += Y; aR.y += Y; bL.y += Y; bR.y += Y;
  uint32_t i0 = mb_vertex(mb, aL, up, v2(0, 0), v3(1, 1, 1)), i1 = mb_vertex(mb, aR, up, v2(1, 0), v3(1, 1, 1));
  uint32_t i2 = mb_vertex(mb, bR, up, v2(1, 1), v3(1, 1, 1)), i3 = mb_vertex(mb, bL, up, v2(0, 1), v3(1, 1, 1));
  mb_quad(mb, i0, i1, i2, i3);
}

/* Linie ueber [s0,s1]; dashed: Strich 3 m / Luecke 6 m; solid: durchgehend (in <=2 m Stuecken) */
static void mark_line(chunk_set *cs, const road_sample *sm, int n, float s0, float s1, float d, float w, int mat, int dashed) {
  if (s1 - s0 < 0.5f) return;
  if (!dashed) {
    for (float s = s0; s < s1 - 1e-3f; s += 2.0f) mark_strip(cs, sm, n, s, fminf(s + 2.0f, s1), d, w, mat);
    return;
  }
  const float period = 9.0f, dash = 3.0f;
  for (float s = floorf(s0 / period) * period; s < s1; s += period) {
    float a = fmaxf(s, s0), b = fminf(s + dash, s1);
    if (b - a < 0.3f) continue;
    for (float q = a; q < b - 1e-3f; q += 2.0f) mark_strip(cs, sm, n, q, fminf(q + 2.0f, b), d, w, mat);
  }
}

/* jr0/jr1: Radius der Kreuzung am Strassenanfang/-ende (0 = keine) -> Markierungen enden davor */
static void add_road(chunk_set *cs, const ts_road *r, float jr0, float jr1) {
  hermite3 h = ts_road_curve(r);
  float len = hermite_length(&h, 32);
  int N = (int)ceilf(len / 2.0f); if (N < 4) N = 4;
  float half = r->width * 0.5f, sh = TS_SHOULDER_W;
  int mat = r->type == ROAD_ASPHALT ? M_ASPHALT_1W : (r->type == ROAD_GRAVEL ? M_ROAD_GRAVEL : M_ROAD_DIRT);
  vec3 up = v3(0, 1, 0);
  struct { vec3 L, R, oL, oR; float s; } prev, cur;
  road_sample *sm = ts_xmalloc((size_t)(N + 1) * sizeof(road_sample));
  float s = 0; vec3 pc = hermite_eval(&h, 0);
  for (int k = 0; k <= N; k++) {
    float t = (float)k / N;
    vec3 c = hermite_eval(&h, t);
    vec3 rr = hermite_right(&h, t);
    if (k > 0) s += v3_len(v3_sub(c, pc));
    pc = c;
    sm[k].c = c; sm[k].rr = rr; sm[k].s = s;
    vec3 cy = v3(c.x, c.y + 0.02f, c.z);
    cur.L = v3_madd(cy, rr, -half); cur.R = v3_madd(cy, rr, half);
    cur.oL = v3_madd(cur.L, rr, -sh); cur.oL.y -= 0.17f;
    cur.oR = v3_madd(cur.R, rr, sh);  cur.oR.y -= 0.17f;
    cur.s = s;
    if (k > 0) {
      vec3 mid = v3_scale(v3_add(v3_add(prev.L, prev.R), v3_add(cur.L, cur.R)), 0.25f);
      chunk_t *ch = get_chunk(cs, mid.x, mid.z);
      float va = prev.s / 8.0f, vb = cur.s / 8.0f;
      ts_meshbuf *mb = &ch->mb[mat];
      uint32_t aL = mb_vertex(mb, prev.L, up, v2(0, va), v3(1, 1, 1));
      uint32_t aR = mb_vertex(mb, prev.R, up, v2(1, va), v3(1, 1, 1));
      uint32_t bL = mb_vertex(mb, cur.L, up, v2(0, vb), v3(1, 1, 1));
      uint32_t bR = mb_vertex(mb, cur.R, up, v2(1, vb), v3(1, 1, 1));
      mb_quad(mb, aL, aR, bR, bL);
      ts_meshbuf *sb = &ch->mb[M_SHOULDER];
      float ua = prev.s * 0.5f, ub = cur.s * 0.5f;
      /* links: aussen(L) -> innen(R) */
      uint32_t a0 = mb_vertex(sb, prev.oL, up, v2(0, ua), v3(1, 1, 1));
      uint32_t a1 = mb_vertex(sb, prev.L, up, v2(1, ua), v3(1, 1, 1));
      uint32_t b0 = mb_vertex(sb, cur.oL, up, v2(0, ub), v3(1, 1, 1));
      uint32_t b1 = mb_vertex(sb, cur.L, up, v2(1, ub), v3(1, 1, 1));
      mb_quad(sb, a0, a1, b1, b0);
      /* rechts: innen(L) -> aussen(R) */
      a0 = mb_vertex(sb, prev.R, up, v2(0, ua), v3(1, 1, 1));
      a1 = mb_vertex(sb, prev.oR, up, v2(1, ua), v3(1, 1, 1));
      b0 = mb_vertex(sb, cur.R, up, v2(0, ub), v3(1, 1, 1));
      b1 = mb_vertex(sb, cur.oR, up, v2(1, ub), v3(1, 1, 1));
      mb_quad(sb, a0, a1, b1, b0);
    }
    prev = cur;
  }

  /* ---- Markierungen (nur Asphalt) ---- */
  if (r->type == ROAD_ASPHALT) {
    float total = sm[N].s;
    float s0 = jr0 > 0 ? jr0 : 0.0f, s1 = total - (jr1 > 0 ? jr1 : 0.0f);
    int nl = r->lanes_fwd + r->lanes_back;
    float lw = nl > 0 ? r->width / nl : TS_LANE_W;
    float dv = -half + r->lanes_back * lw;                  /* Mittellinie (Richtungstrennung) */
    mark_line(cs, sm, N + 1, s0, s1, -half + 0.3f, 0.15f, M_MARK_W, 0);      /* Randlinien */
    mark_line(cs, sm, N + 1, s0, s1, half - 0.3f, 0.15f, M_MARK_W, 0);
    if (r->lanes_fwd > 0 && r->lanes_back > 0) {
      int multi = r->lanes_fwd > 1 || r->lanes_back > 1;
      if (multi) {   /* doppelte, durchgezogene Mittellinie */
        mark_line(cs, sm, N + 1, s0, s1, dv - 0.15f, 0.12f, M_MARK_Y, 0);
        mark_line(cs, sm, N + 1, s0, s1, dv + 0.15f, 0.12f, M_MARK_Y, 0);
      } else mark_line(cs, sm, N + 1, s0, s1, dv, 0.15f, M_MARK_Y, 1);
    }
    for (int i = 1; i < r->lanes_fwd; i++) mark_line(cs, sm, N + 1, s0, s1, dv + lw * i, 0.12f, M_MARK_W, 1);
    for (int j = 1; j < r->lanes_back; j++) mark_line(cs, sm, N + 1, s0, s1, dv - lw * j, 0.12f, M_MARK_W, 1);
  }
  free(sm);
}

/* ---------------- Kreuzungen ---------------- */

/* Knoten, an denen >= 3 Strassenenden zusammentreffen: Asphaltflaeche + Markierungsende */
typedef struct { vec3 c; float r; int n; int mat; } jnode;

static int find_junctions(const ts_map *m, jnode **out, float *jr /* [nroads*2] */) {
  int cap = 0, n = 0; jnode *js = NULL;
  for (int i = 0; i < m->nroads * 2; i++) jr[i] = 0;
  for (int i = 0; i < m->nroads; i++)
    for (int k = 0; k < 2; k++) {
      vec3 p = k ? m->roads[i].p1 : m->roads[i].p0;
      float hw = m->roads[i].width * 0.5f + 0.4f;
      int f = -1;
      for (int j = 0; j < n; j++) if (hypotf(js[j].c.x - p.x, js[j].c.z - p.z) < 1.5f) { f = j; break; }
      if (f < 0) {
        jnode nd = {p, hw, 1, m->roads[i].type == ROAD_ASPHALT};
        TS_ARR_PUSH(js, n, cap, nd);
      } else {
        js[f].c = v3_lerp(js[f].c, p, 1.0f / (js[f].n + 1)); js[f].n++;
        if (hw > js[f].r) js[f].r = hw;
        if (m->roads[i].type == ROAD_ASPHALT) js[f].mat = 1;
      }
    }
  for (int i = 0; i < m->nroads; i++)
    for (int k = 0; k < 2; k++) {
      vec3 p = k ? m->roads[i].p1 : m->roads[i].p0;
      for (int j = 0; j < n; j++) if (js[j].n >= 3 && hypotf(js[j].c.x - p.x, js[j].c.z - p.z) < 1.5f) jr[i * 2 + k] = js[j].r + 0.5f;
    }
  *out = js;
  return n;
}

static void add_junction(chunk_set *cs, const jnode *j) {
  chunk_t *ch = get_chunk(cs, j->c.x, j->c.z);
  ts_meshbuf *mb = &ch->mb[j->mat ? M_ASPHALT_1W : M_ROAD_GRAVEL];
  vec3 up = v3(0, 1, 0);
  const int SEG = 20;
  vec3 ctr = v3(j->c.x, j->c.y + 0.025f, j->c.z);
  uint32_t ic = mb_vertex(mb, ctr, up, v2(0.5f, 0.5f), v3(1, 1, 1));
  uint32_t first = 0, prevv = 0;
  for (int k = 0; k <= SEG; k++) {
    float a = (float)k / SEG * 2.0f * TS_PI;
    vec3 p = v3(j->c.x + cosf(a) * j->r, j->c.y + 0.025f, j->c.z + sinf(a) * j->r);
    uint32_t v = mb_vertex(mb, p, up, v2(0.5f + cosf(a) * 0.5f, 0.5f + sinf(a) * 0.5f), v3(1, 1, 1));
    if (k == 0) first = v; else mb_tri(mb, ic, prevv, v);
    prevv = v;
  }
  (void)first;
}

/* ---------------- Haeuser ---------------- */

static const float bld_wall[6][3] = {{0.80f, 0.76f, 0.66f}, {0.72f, 0.45f, 0.35f}, {0.85f, 0.83f, 0.78f},
                                     {0.60f, 0.64f, 0.70f}, {0.78f, 0.70f, 0.45f}, {0.55f, 0.55f, 0.52f}};
static const float bld_roof[3][3] = {{0.45f, 0.17f, 0.12f}, {0.22f, 0.22f, 0.25f}, {0.35f, 0.22f, 0.15f}};

static vec3 bl(const ts_building *b, float lx, float ly, float lz) {   /* lokal -> Welt */
  float s = sinf(b->yaw), c = cosf(b->yaw);
  /* lokale x-Achse = (cos,0,-sin), z-Achse = (sin,0,cos) */
  return v3(b->pos.x + lx * c + lz * s, b->pos.y + ly, b->pos.z - lx * s + lz * c);
}

static void bquad(ts_meshbuf *mb, vec3 a, vec3 b, vec3 c, vec3 d, vec3 col) {
  vec3 n = v3_norm(v3_cross(v3_sub(b, a), v3_sub(d, a)));
  uint32_t i0 = mb_vertex(mb, a, n, v2(0, 0), col), i1 = mb_vertex(mb, b, n, v2(1, 0), col);
  uint32_t i2 = mb_vertex(mb, c, n, v2(1, 1), col), i3 = mb_vertex(mb, d, n, v2(0, 1), col);
  mb_quad(mb, i0, i1, i2, i3);
}

static void add_building(chunk_set *cs, const ts_building *b) {
  chunk_t *ch = get_chunk(cs, b->pos.x, b->pos.z);
  ts_meshbuf *mb = &ch->mb[M_BUILD];
  float hw = b->w * 0.5f, hd = b->d * 0.5f, h = b->h, rh = b->roof;
  const float *wc = bld_wall[((unsigned)b->type) % 6], *rc = bld_roof[((unsigned)b->type / 6) % 3];
  vec3 wall = v3(wc[0], wc[1], wc[2]), roof = v3(rc[0], rc[1], rc[2]);
  vec3 win = v3(0.05f, 0.07f, 0.1f);
  /* Waende (Normalen nach aussen, CCW von aussen gesehen) */
  bquad(mb, bl(b, -hw, 0, hd), bl(b, hw, 0, hd), bl(b, hw, h, hd), bl(b, -hw, h, hd), wall);      /* +z (Strassenseite) */
  bquad(mb, bl(b, hw, 0, -hd), bl(b, -hw, 0, -hd), bl(b, -hw, h, -hd), bl(b, hw, h, -hd), wall);  /* -z */
  bquad(mb, bl(b, hw, 0, hd), bl(b, hw, 0, -hd), bl(b, hw, h, -hd), bl(b, hw, h, hd), wall);      /* +x */
  bquad(mb, bl(b, -hw, 0, -hd), bl(b, -hw, 0, hd), bl(b, -hw, h, hd), bl(b, -hw, h, -hd), wall);  /* -x */
  if (rh > 0.2f) {   /* Satteldach: First entlang x */
    bquad(mb, bl(b, -hw - 0.4f, h, hd + 0.4f), bl(b, hw + 0.4f, h, hd + 0.4f), bl(b, hw + 0.4f, h + rh, 0), bl(b, -hw - 0.4f, h + rh, 0), roof);
    bquad(mb, bl(b, hw + 0.4f, h, -hd - 0.4f), bl(b, -hw - 0.4f, h, -hd - 0.4f), bl(b, -hw - 0.4f, h + rh, 0), bl(b, hw + 0.4f, h + rh, 0), roof);
    vec3 n1 = v3_norm(v3_cross(v3_sub(bl(b, hw, h, -hd), bl(b, hw, h, hd)), v3_sub(bl(b, hw, h + rh, 0), bl(b, hw, h, hd))));
    uint32_t a0 = mb_vertex(mb, bl(b, hw, h, hd), n1, v2(0, 0), wall), a1 = mb_vertex(mb, bl(b, hw, h, -hd), n1, v2(1, 0), wall);
    uint32_t a2 = mb_vertex(mb, bl(b, hw, h + rh, 0), n1, v2(0.5f, 1), wall);
    mb_tri(mb, a0, a1, a2);
    vec3 n2 = v3_neg(n1);
    uint32_t c0 = mb_vertex(mb, bl(b, -hw, h, -hd), n2, v2(0, 0), wall), c1 = mb_vertex(mb, bl(b, -hw, h, hd), n2, v2(1, 0), wall);
    uint32_t c2 = mb_vertex(mb, bl(b, -hw, h + rh, 0), n2, v2(0.5f, 1), wall);
    mb_tri(mb, c0, c1, c2);
  } else {           /* Flachdach */
    bquad(mb, bl(b, -hw, h, hd), bl(b, hw, h, hd), bl(b, hw, h, -hd), bl(b, -hw, h, -hd), roof);
  }
  /* Fenster auf den beiden Laengsseiten (dunkle Quads knapp vor der Wand) */
  int cols = (int)(b->w / 3.2f); if (cols < 1) cols = 1;
  int rows = (int)(h / 3.0f); if (rows < 1) rows = 1;
  float cw = b->w / cols;
  for (int side = 0; side < 2; side++) {
    float zf = side ? -hd - 0.03f : hd + 0.03f;
    for (int r = 0; r < rows; r++) for (int c = 0; c < cols; c++) {
      float cx = -hw + cw * (c + 0.5f), cy = 1.0f + r * 3.0f;
      if (r == 0 && side == 0 && c == cols / 2) continue;   /* Tuer-Position frei */
      if (side == 0)
        bquad(mb, bl(b, cx - 0.5f, cy, zf), bl(b, cx + 0.5f, cy, zf), bl(b, cx + 0.5f, cy + 1.2f, zf), bl(b, cx - 0.5f, cy + 1.2f, zf), win);
      else
        bquad(mb, bl(b, cx + 0.5f, cy, zf), bl(b, cx - 0.5f, cy, zf), bl(b, cx - 0.5f, cy + 1.2f, zf), bl(b, cx + 0.5f, cy + 1.2f, zf), win);
    }
  }
  if (b->h > 2.5f) {  /* Tuer (Strassenseite) */
    float zf = hd + 0.03f;
    bquad(mb, bl(b, -0.55f, 0, zf), bl(b, 0.55f, 0, zf), bl(b, 0.55f, 2.1f, zf), bl(b, -0.55f, 2.1f, zf), v3(0.25f, 0.14f, 0.08f));
  }
}

/* ---------------- Flaechen ---------------- */

static void add_area_tri(chunk_set *cs, const ts_area *a) {
  /* 3 cm unter die Strassen legen: vermeidet Z-Fighting bei gleicher Hoehe (Z-Buffer-Praezision) */
  vec3 p0 = a->p[0], p1 = a->p[1], p2 = a->p[2];
  p0.y -= 0.03f; p1.y -= 0.03f; p2.y -= 0.03f;
  vec3 n = v3_cross(v3_sub(p1, p0), v3_sub(p2, p0));
  if (n.y < 0) { vec3 t = p1; p1 = p2; p2 = t; n = v3_neg(n); }
  n = v3_norm(n);
  int mat = a->type == AREA_GRASS ? M_GRASS : (a->type == AREA_FOREST ? M_FOREST : (a->type == AREA_DIRT ? M_DIRT : M_GRAVEL));
  vec3 cen = v3_scale(v3_add(v3_add(p0, p1), p2), 1.0f / 3.0f);
  chunk_t *ch = get_chunk(cs, cen.x, cen.z);
  ts_meshbuf *mb = &ch->mb[mat];
  float uvs = mat_uv_scale[mat];
  vec3 w = v3(1, 1, 1);
  uint32_t i0 = mb_vertex(mb, p0, n, v2(p0.x * uvs, p0.z * uvs), w);
  uint32_t i1 = mb_vertex(mb, p1, n, v2(p1.x * uvs, p1.z * uvs), w);
  uint32_t i2 = mb_vertex(mb, p2, n, v2(p2.x * uvs, p2.z * uvs), w);
  mb_tri(mb, i0, i1, i2);
}

/* ---------------- Baeume ---------------- */

static void add_cone(ts_meshbuf *mb, vec3 base, float radius, float height, int segs, float rot, vec3 col) {
  vec3 apex = v3(base.x, base.y + height, base.z);
  uint32_t ap = mb_vertex(mb, apex, v3(0, 1, 0), v2(0.5f, 1), col);
  uint32_t first = mb->nv;
  for (int i = 0; i <= segs; i++) {
    float a = rot + 2.0f * TS_PI * i / segs;
    vec3 n = v3_norm(v3(cosf(a), 0.5f, sinf(a)));
    mb_vertex(mb, v3(base.x + cosf(a) * radius, base.y, base.z + sinf(a) * radius), n, v2(0, 0), col);
  }
  for (int i = 0; i < segs; i++) mb_tri(mb, first + i, ap, first + i + 1);
}

static void add_tree(chunk_set *cs, const ts_tree *t, ts_rng *rng) {
  chunk_t *ch = get_chunk(cs, t->pos.x, t->pos.z);
  ts_meshbuf *mb = &ch->mb[M_TREES];
  float s = t->scale > 0.1f ? t->scale : 1.0f;
  float g = 0.8f + 0.4f * ts_rng_float(rng);
  vec3 trunk = v3(0.20f * g, 0.12f * g, 0.06f * g);
  mb_box(mb, v3(t->pos.x, t->pos.y + 1.0f * s, t->pos.z), v3(0.18f * s, 1.0f * s, 0.18f * s), trunk, 1.0f);
  if (t->type == TREE_PINE) {
    vec3 leaf = v3(0.03f * g, 0.12f * g, 0.04f * g);
    add_cone(mb, v3(t->pos.x, t->pos.y + 1.2f * s, t->pos.z), 1.7f * s, 3.6f * s, 8, t->yaw, leaf);
    add_cone(mb, v3(t->pos.x, t->pos.y + 3.2f * s, t->pos.z), 1.2f * s, 3.0f * s, 8, t->yaw + 0.4f, leaf);
  } else {
    vec3 leaf = v3(0.06f * g, 0.20f * g, 0.04f * g);
    int segs = 7;
    vec3 ctr = v3(t->pos.x, t->pos.y + 3.4f * s, t->pos.z);
    float R = 1.9f * s, H = 1.7f * s;
    uint32_t top = mb_vertex(mb, v3(ctr.x, ctr.y + H, ctr.z), v3(0, 1, 0), v2(0, 0), leaf);
    uint32_t bot = mb_vertex(mb, v3(ctr.x, ctr.y - H, ctr.z), v3(0, -1, 0), v2(0, 0), leaf);
    uint32_t first = mb->nv;
    for (int i = 0; i <= segs; i++) {
      float a = t->yaw + 2.0f * TS_PI * i / segs;
      mb_vertex(mb, v3(ctr.x + cosf(a) * R, ctr.y, ctr.z + sinf(a) * R), v3(cosf(a), 0, sinf(a)), v2(0, 0), leaf);
    }
    for (int i = 0; i < segs; i++) {
      mb_tri(mb, first + i, top, first + i + 1);
      mb_tri(mb, first + i, first + i + 1, bot);
    }
  }
}

static int near_road(const ts_map *m, float x, float z, float margin) {
  for (int i = 0; i < m->nroads; i++) {
    const ts_road_cache *c = &m->rc[i];
    float e = margin;
    if (x < c->minx - e || x > c->maxx + e || z < c->minz - e || z > c->maxz + e) continue;
    float lim = c->half + c->shoulder + margin;
    for (int k = 0; k + 1 < c->n; k++) {
      vec3 a = c->pts[k], b = c->pts[k + 1];
      float abx = b.x - a.x, abz = b.z - a.z, l2 = abx * abx + abz * abz;
      float t = l2 > 1e-9f ? ((x - a.x) * abx + (z - a.z) * abz) / l2 : 0;
      t = ts_clampf(t, 0, 1);
      float dx = x - (a.x + abx * t), dz = z - (a.z + abz * t);
      if (dx * dx + dz * dz < lim * lim) return 1;
    }
  }
  return 0;
}

static void scatter_forest(chunk_set *cs, ts_map *m, int ai, ts_rng *rng) {
  const ts_area *a = &m->areas[ai];
  if (a->type != AREA_FOREST || a->tree_density <= 0) return;
  float det = (a->p[1].x - a->p[0].x) * (a->p[2].z - a->p[0].z) - (a->p[2].x - a->p[0].x) * (a->p[1].z - a->p[0].z);
  float area = fabsf(det) * 0.5f;
  int n = (int)(area * a->tree_density / 100.0f);
  if (n > 6000) n = 6000;
  ts_rng local; ts_rng_seed(&local, 9001u + (uint32_t)ai * 7919u);
  for (int i = 0; i < n; i++) {
    float r1 = sqrtf(ts_rng_float(&local)), r2 = ts_rng_float(&local);
    float w0 = 1 - r1, w1 = r1 * (1 - r2), w2 = r1 * r2;
    vec3 p = v3(w0 * a->p[0].x + w1 * a->p[1].x + w2 * a->p[2].x,
                w0 * a->p[0].y + w1 * a->p[1].y + w2 * a->p[2].y,
                w0 * a->p[0].z + w1 * a->p[1].z + w2 * a->p[2].z);
    if (near_road(m, p.x, p.z, 3.0f)) continue;
    ts_tree t = {p, ts_rng_float(&local) * 6.28f, (ts_rng_float(&local) < 0.65f) ? TREE_PINE : TREE_ROUND,
                 0.7f + 0.7f * ts_rng_float(&local)};
    add_tree(cs, &t, rng);
  }
}

/* ---------------- Aufbau ---------------- */

static void push_mesh(ts_map_render *mr, ts_mesh_id id) {
  TS_ARR_PUSH(mr->meshes, mr->nmeshes, mr->capmeshes, id);
}

void ts_map_render_free(ts_map_render *mr) {
  if (!mr->be) return;
  for (int i = 0; i < mr->nmeshes; i++) mr->be->mesh_destroy(mr->rd, mr->meshes[i]);
  for (int i = 0; i < 16; i++) if (mr->tex[i] >= 0) mr->be->texture_destroy(mr->rd, mr->tex[i]);
  free(mr->meshes); free(mr->inst);
  memset(mr, 0, sizeof *mr);
}

void ts_map_render_build(ts_map_render *mr, ts_map *m, const ts_backend *be, ts_renderer *rd) {
  ts_map_render_free(mr);
  mr->be = be; mr->rd = rd;
  for (int i = 0; i < 16; i++) mr->tex[i] = TS_INVALID;
  if (!m->cache_valid) ts_map_update_cache(m);

  for (int k = 0; k < M_TREES; k++) {
    int sz = (k <= M_ASPHALT_1W || k == M_ROAD_GRAVEL || k == M_ROAD_DIRT) ? 128 : 64;
    float *px = make_tex(k, sz);
    ts_texture_desc td = {sz, sz, px};
    mr->tex[k] = be->texture_create(rd, &td);
    free(px);
  }

  chunk_set cs; memset(&cs, 0, sizeof cs);
  ts_rng rng; ts_rng_seed(&rng, 4242);
  float *jr = ts_xcalloc((size_t)(m->nroads * 2 + 2), sizeof(float));
  jnode *js = NULL; int njs = find_junctions(m, &js, jr);
  for (int i = 0; i < m->nroads; i++) add_road(&cs, &m->roads[i], jr[i * 2], jr[i * 2 + 1]);
  for (int j = 0; j < njs; j++) if (js[j].n >= 3) add_junction(&cs, &js[j]);
  free(js); free(jr);
  for (int i = 0; i < m->nbuildings; i++) add_building(&cs, &m->buildings[i]);
  for (int i = 0; i < m->nareas; i++) { add_area_tri(&cs, &m->areas[i]); scatter_forest(&cs, m, i, &rng); }
  for (int i = 0; i < m->ntrees; i++) add_tree(&cs, &m->trees[i], &rng);

  /* Basisboden (sehr gross) */
  {
    ts_meshbuf mb; mb_init(&mb);
    mb_grid(&mb, -4000, -4000, 8000, 8000, -0.1f, 80, 80, 0.2f, v3(1, 1, 1));
    ts_mesh_id id = mb_upload(&mb, be, rd);
    mb_free(&mb);
    push_mesh(mr, id);
    ts_instance in = {id, mr->tex[M_GRASS], m4_identity(), v3(0.85f, 0.85f, 0.85f), TS_INST_VISIBLE | TS_INST_NO_SHADOW, NULL, 0, 0};
    TS_ARR_PUSH(mr->inst, mr->ninst, mr->capinst, in);
  }

  for (int c = 0; c < cs.n; c++) {
    for (int k = 0; k < M_COUNT; k++) {
      ts_meshbuf *mb = &cs.c[c].mb[k];
      if (mb->ni > 0) {
        ts_mesh_id id = mb_upload(mb, be, rd);
        push_mesh(mr, id);
        ts_instance in = {id, k >= M_TREES ? TS_INVALID : mr->tex[k], m4_identity(), v3(1, 1, 1),
                          TS_INST_VISIBLE | (k == M_TREES ? TS_INST_DOUBLE_SIDED : 0) | (k < M_TREES ? TS_INST_NO_SHADOW : 0), NULL, 0, 0};
        TS_ARR_PUSH(mr->inst, mr->ninst, mr->capinst, in);
      }
      mb_free(mb);
    }
  }
  free(cs.c);
}

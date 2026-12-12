#include <stdlib.h>
#include <string.h>
#include "game/map.h"
#include "core/util.h"

/* ====================================================================== */
/* Container                                                              */
/* ====================================================================== */

void ts_map_init(ts_map *m) {
  memset(m, 0, sizeof *m);
  strcpy(m->name, "unnamed");
  m->spawn_pos = v3(0, 0.5f, 0);
}

static void free_cache(ts_map *m) {
  if (m->rc) {
    for (int i = 0; i < m->nroads; i++) free(m->rc[i].pts);
    free(m->rc);
    m->rc = NULL;
  }
  m->cache_valid = 0;
}

void ts_map_free(ts_map *m) {
  free_cache(m);
  free(m->roads); free(m->areas); free(m->trees); free(m->buildings); free(m->prefabs);
  ts_map_init(m);
}

int ts_map_add_road(ts_map *m, ts_road r) { TS_ARR_PUSH(m->roads, m->nroads, m->caproads, r); m->cache_valid = 0; return m->nroads - 1; }
int ts_map_add_area(ts_map *m, ts_area a) { TS_ARR_PUSH(m->areas, m->nareas, m->capareas, a); return m->nareas - 1; }
int ts_map_add_building(ts_map *m, ts_building b) { TS_ARR_PUSH(m->buildings, m->nbuildings, m->capbuildings, b); return m->nbuildings - 1; }
void ts_map_remove_building(ts_map *m, int i) {
  if (i < 0 || i >= m->nbuildings) return;
  memmove(&m->buildings[i], &m->buildings[i + 1], (size_t)(m->nbuildings - i - 1) * sizeof(ts_building));
  m->nbuildings--;
}
int ts_map_add_tree(ts_map *m, ts_tree t) { TS_ARR_PUSH(m->trees, m->ntrees, m->captrees, t); return m->ntrees - 1; }

void ts_map_remove_road(ts_map *m, int i) {
  if (i < 0 || i >= m->nroads) return;
  memmove(&m->roads[i], &m->roads[i + 1], (size_t)(m->nroads - i - 1) * sizeof(ts_road));
  m->nroads--; m->cache_valid = 0;
}
void ts_map_remove_area(ts_map *m, int i) {
  if (i < 0 || i >= m->nareas) return;
  memmove(&m->areas[i], &m->areas[i + 1], (size_t)(m->nareas - i - 1) * sizeof(ts_area));
  m->nareas--;
}
void ts_map_remove_tree(ts_map *m, int i) {
  if (i < 0 || i >= m->ntrees) return;
  memmove(&m->trees[i], &m->trees[i + 1], (size_t)(m->ntrees - i - 1) * sizeof(ts_tree));
  m->ntrees--;
}

ts_road ts_road_default(vec3 p0, float yaw0, vec3 p1, float yaw1) {
  ts_road r;
  memset(&r, 0, sizeof r);
  r.p0 = p0; r.yaw0 = yaw0; r.p1 = p1; r.yaw1 = yaw1;
  r.type = ROAD_ASPHALT;
  r.lanes_fwd = 1; r.lanes_back = 1;
  r.width = TS_LANE_W * 2;
  r.tension = 1.0f;
  return r;
}

hermite3 ts_road_curve(const ts_road *r) {
  return hermite_from_endpoints(r->p0, r->yaw0, r->p1, r->yaw1, r->tension > 0 ? r->tension : 1.0f);
}

/* ====================================================================== */
/* Datei-Format (Text)                                                    */
/*   map <name>                                                           */
/*   spawn x y z yaw                                                      */
/*   road type width lanesF lanesB tension  x0 y0 z0 yaw0  x1 y1 z1 yaw1  */
/*   area type density  x1 y1 z1  x2 y2 z2  x3 y3 z3                      */
/*   tree type scale  x y z yaw                                           */
/* ====================================================================== */

int ts_map_save(const ts_map *m, const char *path) {
  FILE *f = fopen(path, "w");
  if (!f) return 0;
  fprintf(f, "# TruckSim map\nmap %s\n", m->name);
  fprintf(f, "spawn %g %g %g %g\n", m->spawn_pos.x, m->spawn_pos.y, m->spawn_pos.z, m->spawn_yaw);
  for (int i = 0; i < m->nprefabs; i++) {
    const ts_prefab *p = &m->prefabs[i];
    fprintf(f, "prefab %d  %g %g %g %g  %g %g\n", p->type, p->pos.x, p->pos.y, p->pos.z, p->yaw, p->p0, p->p1);
  }
  for (int i = 0; i < m->nroads; i++) {
    const ts_road *r = &m->roads[i];
    if (r->prefab) continue;     /* kommt aus dem Prefab */
    fprintf(f, "road %d %g %d %d %g  %g %g %g %g  %g %g %g %g\n", r->type, r->width, r->lanes_fwd, r->lanes_back, r->tension,
            r->p0.x, r->p0.y, r->p0.z, r->yaw0, r->p1.x, r->p1.y, r->p1.z, r->yaw1);
  }
  for (int i = 0; i < m->nareas; i++) {
    const ts_area *a = &m->areas[i];
    fprintf(f, "area %d %g  %g %g %g  %g %g %g  %g %g %g\n", a->type, a->tree_density,
            a->p[0].x, a->p[0].y, a->p[0].z, a->p[1].x, a->p[1].y, a->p[1].z, a->p[2].x, a->p[2].y, a->p[2].z);
  }
  for (int i = 0; i < m->ntrees; i++) {
    const ts_tree *t = &m->trees[i];
    fprintf(f, "tree %d %g  %g %g %g %g\n", t->type, t->scale, t->pos.x, t->pos.y, t->pos.z, t->yaw);
  }
  for (int i = 0; i < m->nbuildings; i++) {
    const ts_building *b = &m->buildings[i];
    fprintf(f, "building %d  %g %g %g %g  %g %g %g %g\n", b->type, b->pos.x, b->pos.y, b->pos.z, b->yaw, b->w, b->d, b->h, b->roof);
  }
  fclose(f);
  return 1;
}

int ts_map_load(ts_map *m, const char *path) {
  FILE *f = fopen(path, "r");
  if (!f) return 0;
  ts_map_free(m);
  char line[512];
  while (fgets(line, sizeof line, f)) {
    if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
    char key[16];
    if (sscanf(line, "%15s", key) != 1) continue;
    const char *rest = line + strlen(key);
    if (!strcmp(key, "map")) {
      while (*rest == ' ') rest++;
      strncpy(m->name, rest, sizeof m->name - 1);
      size_t n = strlen(m->name);
      while (n > 0 && (m->name[n - 1] == '\n' || m->name[n - 1] == '\r')) m->name[--n] = 0;
    } else if (!strcmp(key, "spawn")) {
      sscanf(rest, "%f %f %f %f", &m->spawn_pos.x, &m->spawn_pos.y, &m->spawn_pos.z, &m->spawn_yaw);
    } else if (!strcmp(key, "road")) {
      ts_road r; memset(&r, 0, sizeof r);
      if (sscanf(rest, "%d %f %d %d %f %f %f %f %f %f %f %f %f", &r.type, &r.width, &r.lanes_fwd, &r.lanes_back, &r.tension,
                 &r.p0.x, &r.p0.y, &r.p0.z, &r.yaw0, &r.p1.x, &r.p1.y, &r.p1.z, &r.yaw1) == 13) {
        if (r.type < 0 || r.type >= ROAD_TYPE_COUNT) r.type = 0;
        ts_map_add_road(m, r);
      }
    } else if (!strcmp(key, "area")) {
      ts_area a; memset(&a, 0, sizeof a);
      if (sscanf(rest, "%d %f %f %f %f %f %f %f %f %f %f", &a.type, &a.tree_density, &a.p[0].x, &a.p[0].y, &a.p[0].z,
                 &a.p[1].x, &a.p[1].y, &a.p[1].z, &a.p[2].x, &a.p[2].y, &a.p[2].z) == 11) {
        if (a.type < 0 || a.type >= AREA_TYPE_COUNT) a.type = 0;
        ts_map_add_area(m, a);
      }
    } else if (!strcmp(key, "building")) {
      ts_building b; memset(&b, 0, sizeof b);
      if (sscanf(rest, "%d %f %f %f %f %f %f %f %f", &b.type, &b.pos.x, &b.pos.y, &b.pos.z, &b.yaw, &b.w, &b.d, &b.h, &b.roof) == 9)
        ts_map_add_building(m, b);
    } else if (!strcmp(key, "prefab")) {
      ts_prefab p; memset(&p, 0, sizeof p);
      if (sscanf(rest, "%d %f %f %f %f %f %f", &p.type, &p.pos.x, &p.pos.y, &p.pos.z, &p.yaw, &p.p0, &p.p1) == 7 && p.type >= 0 && p.type < PF_TYPE_COUNT)
        TS_ARR_PUSH(m->prefabs, m->nprefabs, m->capprefabs, p);
    } else if (!strcmp(key, "tree")) {
      ts_tree t; memset(&t, 0, sizeof t);
      if (sscanf(rest, "%d %f %f %f %f %f", &t.type, &t.scale, &t.pos.x, &t.pos.y, &t.pos.z, &t.yaw) == 6) {
        if (t.type < 0 || t.type >= TREE_TYPE_COUNT) t.type = 0;
        ts_map_add_tree(m, t);
      }
    }
  }
  fclose(f);
  ts_map_regen_prefabs(m);
  return 1;
}

/* ====================================================================== */
/* Demo-Karte: Rundkurs mit Huegeln, Schotterweg, Wald                    */
/* ====================================================================== */

void ts_map_make_demo(ts_map *m) {
  ts_map_free(m);
  strcpy(m->name, "Demo");
  m->spawn_pos = v3(0, 0.6f, 5);
  m->spawn_yaw = 0.0f;
  float Y = TS_PI;
  /* Gerade vom Spawn nach Norden (+Z), dann Kurve rechts (Richtung +X), zurueck */
  ts_road r;
  r = ts_road_default(v3(0, 0, -40), 0, v3(0, 0, 120), 0);             ts_map_add_road(m, r);
  r = ts_road_default(v3(0, 0, 120), 0, v3(60, 3, 190), TS_PI * 0.5f); ts_map_add_road(m, r);
  r = ts_road_default(v3(60, 3, 190), TS_PI * 0.5f, v3(200, 8, 190), TS_PI * 0.5f); ts_map_add_road(m, r);
  r = ts_road_default(v3(200, 8, 190), TS_PI * 0.5f, v3(260, 4, 120), Y);  ts_map_add_road(m, r);
  r = ts_road_default(v3(260, 4, 120), Y, v3(260, 0, 0), Y);               ts_map_add_road(m, r);
  /* Schotterstrasse abzweigend */
  r = ts_road_default(v3(260, 0, 0), Y, v3(200, 0, -80), Y + 0.6f);
  r.type = ROAD_GRAVEL; r.width = 5.0f; ts_map_add_road(m, r);
  /* Einspurige Erdstrasse */
  r = ts_road_default(v3(200, 0, -80), Y + 0.6f, v3(120, 0, -100), TS_PI * 1.5f);
  r.type = ROAD_DIRT; r.width = 4.0f; r.lanes_fwd = 1; r.lanes_back = 0; ts_map_add_road(m, r);

  /* Flaechen: Wiese rechts+links der ersten Strasse, Wald, Erde, Schotter */
  ts_area a;
  memset(&a, 0, sizeof a);
  a.type = AREA_GRASS;
  a.p[0] = v3(-60, 0, -60); a.p[1] = v3(-60, 0, 130); a.p[2] = v3(60, 0, 130); ts_map_add_area(m, a);
  a.p[0] = v3(-60, 0, -60); a.p[1] = v3(60, 0, 130);  a.p[2] = v3(60, 0, -60); ts_map_add_area(m, a);
  a.type = AREA_FOREST; a.tree_density = 1.2f;
  a.p[0] = v3(-120, 0, -60); a.p[1] = v3(-120, 0, 160); a.p[2] = v3(-60, 0, 130); ts_map_add_area(m, a);
  a.p[0] = v3(-120, 0, -60); a.p[1] = v3(-60, 0, 130);  a.p[2] = v3(-60, 0, -60); ts_map_add_area(m, a);
  a.type = AREA_FOREST; a.tree_density = 0.8f;
  a.p[0] = v3(80, 4, 20); a.p[1] = v3(80, 5, 150); a.p[2] = v3(230, 5, 150); ts_map_add_area(m, a);
  a.type = AREA_DIRT; a.tree_density = 0;
  a.p[0] = v3(100, 0, 30); a.p[1] = v3(160, 0, 60); a.p[2] = v3(100, 0, 80); ts_map_add_area(m, a);
  a.type = AREA_GRAVEL;
  a.p[0] = v3(-30, 0, -60); a.p[1] = v3(-30, 0, -40); a.p[2] = v3(30, 0, -40); ts_map_add_area(m, a);

  /* Einzelbaeume */
  ts_tree t;
  for (int i = 0; i < 12; i++) {
    t.type = i & 1; t.scale = 1.0f + 0.1f * (i % 4); t.yaw = i * 0.7f;
    t.pos = v3(8 + (i % 3) * 3.0f, 0, -30 + i * 12.0f); ts_map_add_tree(m, t);
  }
}

/* ====================================================================== */
/* Bodenabfrage                                                           */
/* ====================================================================== */

void ts_map_update_cache(ts_map *m) {
  free_cache(m);
  if (m->nroads == 0) { m->cache_valid = 1; return; }
  m->rc = ts_xcalloc((size_t)m->nroads, sizeof(ts_road_cache));
  for (int i = 0; i < m->nroads; i++) {
    const ts_road *r = &m->roads[i];
    ts_road_cache *c = &m->rc[i];
    hermite3 h = ts_road_curve(r);
    float len = hermite_length(&h, 32);
    int n = (int)ceilf(len / 2.0f); if (n < 4) n = 4;
    c->n = n + 1;
    c->pts = ts_xmalloc((size_t)c->n * sizeof(vec3));
    c->minx = c->minz = 1e30f; c->maxx = c->maxz = -1e30f;
    for (int k = 0; k <= n; k++) {
      vec3 p = hermite_eval(&h, (float)k / n);
      c->pts[k] = p;
      c->minx = ts_minf(c->minx, p.x); c->maxx = ts_maxf(c->maxx, p.x);
      c->minz = ts_minf(c->minz, p.z); c->maxz = ts_maxf(c->maxz, p.z);
    }
    c->half = r->width * 0.5f;
    c->shoulder = TS_SHOULDER_W;
    c->type = r->type;
    float e = c->half + c->shoulder + 0.5f;
    c->minx -= e; c->maxx += e; c->minz -= e; c->maxz += e;
  }
  m->cache_valid = 1;
}

static int point_in_tri_xz(const ts_area *a, float x, float z, float *l0, float *l1, float *l2) {
  float x0 = a->p[0].x, z0 = a->p[0].z, x1 = a->p[1].x, z1 = a->p[1].z, x2 = a->p[2].x, z2 = a->p[2].z;
  float det = (x1 - x0) * (z2 - z0) - (x2 - x0) * (z1 - z0);
  if (fabsf(det) < 1e-9f) return 0;
  float b1 = ((x - x0) * (z2 - z0) - (z - z0) * (x2 - x0)) / det;
  float b2 = ((z - z0) * (x1 - x0) - (x - x0) * (z1 - z0)) / det;
  float b0 = 1.0f - b1 - b2;
  if (b0 < 0 || b1 < 0 || b2 < 0) return 0;
  *l0 = b0; *l1 = b1; *l2 = b2;
  return 1;
}

float ts_surface_grip(ts_surface s) {
  switch (s) {
    case SURF_ASPHALT: return 1.0f;
    case SURF_GRAVEL: return 0.65f;
    case SURF_DIRT: return 0.6f;
    case SURF_GRASS: return 0.5f;
    default: return 0.5f;
  }
}
float ts_surface_rolling_resistance(ts_surface s) {
  switch (s) {
    case SURF_ASPHALT: return 0.008f;
    case SURF_GRAVEL: return 0.03f;
    case SURF_DIRT: return 0.04f;
    case SURF_GRASS: return 0.07f;
    default: return 0.05f;
  }
}

int ts_map_query(ts_map *m, float x, float z, ts_ground *g) {
  if (!m->cache_valid) ts_map_update_cache(m);
  g->y = -0.1f; g->normal = v3(0, 1, 0); g->surface = SURF_GRASS; g->on_road = 0; g->road_index = -1;
  int hit = 0;

  /* Flaechen (hoechste gewinnt) */
  for (int i = 0; i < m->nareas; i++) {
    const ts_area *a = &m->areas[i];
    float l0, l1, l2;
    if (!point_in_tri_xz(a, x, z, &l0, &l1, &l2)) continue;
    float y = l0 * a->p[0].y + l1 * a->p[1].y + l2 * a->p[2].y;
    if (hit && y < g->y) continue;
    vec3 n = v3_cross(v3_sub(a->p[1], a->p[0]), v3_sub(a->p[2], a->p[0]));
    n = v3_norm(n); if (n.y < 0) n = v3_neg(n);
    g->y = y; g->normal = n; g->road_index = -1; g->on_road = 0;
    g->surface = (a->type == AREA_DIRT) ? SURF_DIRT : (a->type == AREA_GRAVEL ? SURF_GRAVEL : SURF_GRASS);
    hit = 1;
  }

  /* Strassen: naechster Mittellinienpunkt; Strasse hat Vorrang */
  float best = 1e30f; int bi = -1; float by = 0, bd = 0; vec3 bt = v3(0, 0, 1);
  for (int i = 0; i < m->nroads; i++) {
    const ts_road_cache *c = &m->rc[i];
    if (x < c->minx || x > c->maxx || z < c->minz || z > c->maxz) continue;
    for (int k = 0; k + 1 < c->n; k++) {
      vec3 a = c->pts[k], b = c->pts[k + 1];
      float abx = b.x - a.x, abz = b.z - a.z;
      float l2 = abx * abx + abz * abz;
      float t = l2 > 1e-9f ? ((x - a.x) * abx + (z - a.z) * abz) / l2 : 0.0f;
      t = ts_clampf(t, 0.0f, 1.0f);
      float dx = x - (a.x + abx * t), dz = z - (a.z + abz * t);
      float d = sqrtf(dx * dx + dz * dz);
      float score = d - c->half;
      if (score < best && d <= c->half + c->shoulder) {
        best = score; bi = i; by = a.y + (b.y - a.y) * t; bd = d;
        bt = v3_norm(v3_sub(b, a));
      }
    }
  }
  if (bi >= 0) {
    const ts_road_cache *c = &m->rc[bi];
    if (bd <= c->half) {
      g->y = by + 0.02f;
      g->surface = c->type == ROAD_ASPHALT ? SURF_ASPHALT : (c->type == ROAD_GRAVEL ? SURF_GRAVEL : SURF_DIRT);
      g->on_road = 1;
    } else {
      g->y = by + 0.02f - 0.17f * (bd - c->half) / c->shoulder;
      g->surface = SURF_GRAVEL;
      g->on_road = 0;
    }
    g->road_index = bi;
    vec3 r = v3_norm(v3_cross(bt, v3(0, 1, 0)));
    vec3 n = v3_cross(bt, r);
    g->normal = n.y > 0 ? v3_norm(n) : v3(0, 1, 0);
    hit = 1;
  }
  return hit;
}

/* ====================================================================== */
/* Tracks                                                                 */
/* ====================================================================== */

int ts_road_lane_count(const ts_road *r) { return r->lanes_fwd + r->lanes_back; }
int ts_road_lane_reverse(const ts_road *r, int lane) { return lane >= r->lanes_fwd; }

void ts_map_track_path(const ts_map *m, int road, int lane, ts_path_anim *out) {
  const ts_road *r = &m->roads[road];
  int nl = ts_road_lane_count(r);
  float lw = nl > 0 ? r->width / nl : TS_LANE_W;
  int rev = ts_road_lane_reverse(r, lane);
  int idx = rev ? lane - r->lanes_fwd : lane;
  /* Mittellinie (Richtungstrennung) liegt bei dv (rechts positiv, Segmentrichtung); Gegenspuren liegen links davon */
  float dv = -r->width * 0.5f + r->lanes_back * lw;
  float d = rev ? lw * (idx + 0.5f) - dv : dv + lw * (idx + 0.5f);   /* Abstand von der Mitte nach rechts (in Fahrtrichtung der Spur) */
  vec3 p0, p1; float y0, y1;
  if (!rev) { p0 = r->p0; y0 = r->yaw0; p1 = r->p1; y1 = r->yaw1; }
  else      { p0 = r->p1; y0 = r->yaw1 + TS_PI; p1 = r->p0; y1 = r->yaw0 + TS_PI; }
  p0 = v3_madd(p0, ts_yaw_right(y0), d);
  p1 = v3_madd(p1, ts_yaw_right(y1), d);
  memset(out, 0, sizeof *out);
  out->curve = hermite_from_endpoints(p0, y0, p1, y1, r->tension > 0 ? r->tension : 1.0f);
  out->length = hermite_length(&out->curve, 48);
  out->speed = 10.0f; out->offset = 0; out->loop = 0; out->align_to_path = 1;
}

int ts_map_next_tracks(const ts_map *m, int road, int lane, int *out_road, int *out_lane, int max) {
  const ts_road *r = &m->roads[road];
  int rev = ts_road_lane_reverse(r, lane);
  int idx = rev ? lane - r->lanes_fwd : lane;
  vec3 e = rev ? r->p0 : r->p1;
  float eyaw = rev ? r->yaw0 + TS_PI : r->yaw1;
  int nc = 0;
  for (int i = 0; i < m->nroads && nc < max; i++) {
    if (i == road) continue;
    const ts_road *o = &m->roads[i];
    for (int orev = 0; orev < 2; orev++) {
      vec3 s = orev ? o->p1 : o->p0;
      float syaw = orev ? o->yaw1 + TS_PI : o->yaw0;
      if (v3_len(v3_sub(s, e)) > 1.5f) continue;
      float dy = fmodf(fabsf(syaw - eyaw), 2.0f * TS_PI); if (dy > TS_PI) dy = 2.0f * TS_PI - dy;
      /* an Kreuzungen sind auch Abbiegewinkel bis ~100 Grad erlaubt, sonst nur geradeaus */
      if (dy > 1.75f) continue;
      int nf = orev ? o->lanes_back : o->lanes_fwd;
      if (nf <= 0) continue;
      int nidx = idx < nf ? idx : nf - 1;
      out_road[nc] = i; out_lane[nc] = orev ? o->lanes_fwd + nidx : nidx; nc++;
      break;
    }
  }
  return nc;
}

int ts_map_next_track(const ts_map *m, int road, int lane, int *out_road, int *out_lane) {
  int cr[16], cl[16];
  int nc = ts_map_next_tracks(m, road, lane, cr, cl, 16);
  if (nc == 0) return 0;
  /* Bei mehreren Abzweigen: deterministisch pseudo-zufaellig aus Strasse/Spur */
  int pick = nc > 1 ? (int)(((unsigned)road * 2654435761u + (unsigned)lane * 40503u) >> 7) % nc : 0;
  *out_road = cr[pick]; *out_lane = cl[pick];
  return 1;
}

int ts_map_split_road(ts_map *m, int i, float t) {
  if (i < 0 || i >= m->nroads || t < 0.05f || t > 0.95f) return -1;
  ts_road a = m->roads[i];
  hermite3 h = ts_road_curve(&a);
  vec3 p = hermite_eval(&h, t);
  vec3 tg = hermite_tangent(&h, t);
  float yaw = atan2f(tg.x, tg.z);
  ts_road b = a;
  a.p1 = p; a.yaw1 = yaw;
  b.p0 = p; b.yaw0 = yaw;
  m->roads[i] = a;
  m->cache_valid = 0;
  return ts_map_add_road(m, b);
}

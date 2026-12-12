/* generator.c - prozedurale Weltkarte: Autobahnring (Prefabs), vier Staedte mit Strassengitter,
 * Haeusern und Waldguertel, Zufahrten ueber Auf-/Abfahrten. Deterministisch (fester Seed). */
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "game/map.h"
#include "core/util.h"

#define GRID_N 4            /* Bloecke je Richtung */
#define BLOCK 70.0f
#define TOWN_OFFSET 470.0f  /* Abstand Stadtmitte - Autobahnachse */
#define RING_R 300.0f

static float yaw_of(vec3 d) { return atan2f(d.x, d.z); }

/* fuegt Prefab an der Pose ein und schiebt die Pose an sein Ende */
static int place(ts_map *m, int type, vec3 *pos, float *yaw, float p0, float p1) {
  ts_prefab p; memset(&p, 0, sizeof p);
  p.type = type; p.pos = *pos; p.yaw = *yaw; p.p0 = p0; p.p1 = p1;
  int idx = ts_map_add_prefab(m, p);
  ts_prefab_exit(&m->prefabs[idx], pos, yaw);
  return idx;
}

static void add_street(ts_map *m, vec3 a, vec3 b) {
  float y = yaw_of(v3_sub(b, a));
  ts_map_add_road(m, ts_road_default(a, y, b, y));
}

static void add_house_row(ts_map *m, ts_rng *rng, vec3 org, vec3 e1, vec3 e2, int rot) {
  /* Block lokal: X entlang e1, Z entlang e2, Groesse BLOCK. Reihe an der "unteren" Seite (Strasse bei z=0),
   * danach um rot*90 Grad um die Blockmitte gedreht. Pinwheel-Anordnung vermeidet Ueberlappung in den Ecken. */
  float x = 8.5f;
  while (x < 50.0f) {
    float w = 8.0f + ts_rng_float(rng) * 5.0f, d = 8.0f + ts_rng_float(rng) * 3.0f;
    if (x + w > 50.0f) break;
    int skip = ts_rng_float(rng) < 0.12f;
    if (!skip) {
      float lx = x + w * 0.5f, lz = 8.5f + d * 0.5f;
      float fx = 0, fz = -1;                  /* Blickrichtung zur Strasse */
      for (int r = 0; r < rot; r++) {         /* 90 Grad um die Blockmitte (35,35) */
        float nx = BLOCK - lz, nz = lx; lx = nx; lz = nz;
        float nfx = -fz, nfz = fx; fx = nfx; fz = nfz;
      }
      vec3 face = v3_add(v3_scale(e1, fx), v3_scale(e2, fz));
      ts_building b; memset(&b, 0, sizeof b);
      b.pos = v3_add(org, v3_add(v3_scale(e1, lx), v3_scale(e2, lz)));
      b.yaw = yaw_of(face);
      b.w = w; b.d = d;
      b.h = 5.0f + ts_rng_float(rng) * 4.5f;
      b.roof = ts_rng_float(rng) < 0.8f ? 2.0f + ts_rng_float(rng) * 1.5f : 0.0f;
      b.type = (int)(ts_rng_float(rng) * 18.0f) % 18;
      ts_map_add_building(m, b);
    }
    x += w + 2.0f + ts_rng_float(rng) * 2.5f;
  }
}

static void make_town(ts_map *m, ts_rng *rng, vec3 centre, vec3 d, vec3 n, vec3 *gate_in, vec3 *gate_out, float *yaw_in) {
  vec3 node[GRID_N + 1][GRID_N + 1];
  for (int i = 0; i <= GRID_N; i++) for (int j = 0; j <= GRID_N; j++)
    node[i][j] = v3_add(centre, v3_add(v3_scale(d, (i - GRID_N / 2) * BLOCK), v3_scale(n, (j - GRID_N / 2) * BLOCK)));
  for (int i = 0; i <= GRID_N; i++) for (int j = 0; j <= GRID_N; j++) {
    if (i < GRID_N) add_street(m, node[i][j], node[i + 1][j]);
    if (j < GRID_N) add_street(m, node[i][j], node[i][j + 1]);
  }
  for (int i = 0; i < GRID_N; i++) for (int j = 0; j < GRID_N; j++)
    for (int rot = 0; rot < 4; rot++) add_house_row(m, rng, node[i][j], d, n, rot);
  *gate_in = node[1][0]; *gate_out = node[3][0];
  *yaw_in = yaw_of(n);
  /* Waldguertel: Ring aus 8 Dreiecken um die Stadt */
  float hin = GRID_N * BLOCK * 0.5f + 12.0f, hout = hin + 130.0f;
  vec3 oc[4], ic[4];
  for (int k = 0; k < 4; k++) {
    float sx = (k == 0 || k == 3) ? -1.0f : 1.0f, sz = (k < 2) ? -1.0f : 1.0f;
    oc[k] = v3_add(centre, v3_add(v3_scale(d, sx * hout), v3_scale(n, sz * hout)));
    ic[k] = v3_add(centre, v3_add(v3_scale(d, sx * hin), v3_scale(n, sz * hin)));
  }
  for (int k = 0; k < 4; k++) {
    int k1 = (k + 1) % 4;
    ts_area a; memset(&a, 0, sizeof a);
    a.type = AREA_FOREST; a.tree_density = 0.55f;
    a.p[0] = oc[k]; a.p[1] = oc[k1]; a.p[2] = ic[k]; ts_map_add_area(m, a);
    a.p[0] = ic[k]; a.p[1] = oc[k1]; a.p[2] = ic[k1]; ts_map_add_area(m, a);
  }
}

static void connector(ts_map *m, vec3 a, float ya, vec3 b, float yb) {
  ts_road r = ts_road_default(a, ya, b, yb);
  r.width = 4.5f; r.lanes_fwd = 1; r.lanes_back = 0; r.tension = 0.6f;
  ts_map_add_road(m, r);
}

void ts_map_make_world(ts_map *m) {
  ts_map_free(m);
  ts_map_init(m);
  strcpy(m->name, "Weltkarte");
  ts_rng rng; ts_rng_seed(&rng, 20261207u);

  const float A = 1800.0f, B = 2400.0f;     /* gerade Seitenlaengen des Rings */
  vec3 pos = v3(1500.0f, 0, -A * 0.5f); float yaw = 0.0f;   /* Start: Ostseite, Fahrtrichtung +Z */
  float Ls[4] = {A, B, A, B};
  vec3 spawn_node = v3_zero(); float spawn_yaw = 0; int have_spawn = 0;

  for (int side = 0; side < 4; side++) {
    vec3 start = pos; float syaw = yaw;
    vec3 d = ts_yaw_dir(syaw), n = ts_yaw_right(syaw);
    float c = Ls[side] * 0.5f;
    place(m, PF_HW_STRAIGHT, &pos, &yaw, c - 370.0f, 0);
    int off = place(m, PF_HW_OFFRAMP, &pos, &yaw, 220.0f, 0);
    place(m, PF_HW_STRAIGHT, &pos, &yaw, 300.0f, 0);
    int on = place(m, PF_HW_ONRAMP, &pos, &yaw, 220.0f, 0);
    place(m, PF_HW_STRAIGHT, &pos, &yaw, Ls[side] - c - 370.0f, 0);

    vec3 centre = v3_add(start, v3_add(v3_scale(d, c), v3_scale(n, TOWN_OFFSET)));
    vec3 gin, gout; float yin;
    make_town(m, &rng, centre, d, n, &gin, &gout, &yin);
    vec3 e1; float ye1, ys2;
    vec3 s2;
    ts_prefab_ramp_end(&m->prefabs[off], &e1, &ye1);
    ts_prefab_ramp_end(&m->prefabs[on], &s2, &ys2);
    connector(m, e1, ye1, gin, yin);                 /* Abfahrt -> Stadt */
    connector(m, gout, yin + TS_PI, s2, ys2);        /* Stadt -> Auffahrt */
    if (side == 0) { spawn_node = v3_add(v3_add(centre, v3_scale(n, -BLOCK)), v3_scale(d, BLOCK * 0.5f)); spawn_yaw = yaw_of(d); have_spawn = 1; }

    for (int k = 0; k < 3; k++) place(m, PF_HW_CURVE, &pos, &yaw, -30.0f, RING_R);
  }
  if (have_spawn) {
    /* Spawn auf der Gitterstrasse j=1 der ersten Stadt, rechte Spur in Fahrtrichtung d */
    vec3 right = ts_yaw_right(spawn_yaw);
    m->spawn_pos = v3_add(spawn_node, v3_scale(right, 1.75f));
    m->spawn_pos.y = 0.6f;
    m->spawn_yaw = spawn_yaw;
  }
}

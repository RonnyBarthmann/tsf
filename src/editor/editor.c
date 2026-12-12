/* editor.c - Karteneditor: Draufsicht (orthographisch), Strassen/Flaechen/Baeume platzieren,
 * ziehen, drehen, Attribute aendern, Hoehe per Mausrad, Z-Buffer-Hoehenansicht, Undo, Speichern.
 * Rendert mit demselben Backend/denselben Kartenmeshes wie das Spiel. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include "editor/editor.h"
#include "core/util.h"
#include "core/tsmath.h"

#define HANDLE_PX 11.0f
#define YAW_HANDLE_PX 40.0f

/* ---------------------------------------------------------------- Hilfen */

static void set_status(ts_editor *e, const char *fmt, ...) {
  va_list ap; va_start(ap, fmt); vsnprintf(e->status, sizeof e->status, fmt, ap); va_end(ap);
  e->status_time = e->time + 4.0;
}

static float mpp(const ts_editor *e) { return e->view_h / (float)(e->H > 0 ? e->H : 1); }

void ts_ed_screen_to_world(const ts_editor *e, int mx, int my, float *wx, float *wz) {
  float m = mpp(e);
  *wx = e->cx + ((float)mx - e->W * 0.5f) * m;
  *wz = e->cz + ((float)my - e->H * 0.5f) * m;
}
static void world_to_screen(const ts_editor *e, float x, float z, float *sx, float *sy) {
  float m = mpp(e);
  *sx = e->W * 0.5f + (x - e->cx) / m;
  *sy = e->H * 0.5f + (z - e->cz) / m;
}

static float wrap_pi(float a) {
  while (a > TS_PI) a -= 2 * TS_PI;
  while (a < -TS_PI) a += 2 * TS_PI;
  return a;
}

/* ---------------------------------------------------------------- Undo */

static void snap_free(ts_ed_snapshot *s) { free(s->roads); free(s->areas); free(s->trees); free(s->prefabs); free(s->buildings); memset(s, 0, sizeof *s); }

static void undo_push(ts_editor *e) {
  ts_map *m = &e->map;
  if (e->nundo == 48) {
    snap_free(&e->undo[0]);
    memmove(&e->undo[0], &e->undo[1], 47 * sizeof(ts_ed_snapshot));
    e->nundo--;
  }
  ts_ed_snapshot *s = &e->undo[e->nundo++];
  memset(s, 0, sizeof *s);
  if (m->nroads) { s->roads = ts_xmalloc((size_t)m->nroads * sizeof(ts_road)); memcpy(s->roads, m->roads, (size_t)m->nroads * sizeof(ts_road)); }
  if (m->nareas) { s->areas = ts_xmalloc((size_t)m->nareas * sizeof(ts_area)); memcpy(s->areas, m->areas, (size_t)m->nareas * sizeof(ts_area)); }
  if (m->ntrees) { s->trees = ts_xmalloc((size_t)m->ntrees * sizeof(ts_tree)); memcpy(s->trees, m->trees, (size_t)m->ntrees * sizeof(ts_tree)); }
  if (m->nprefabs) { s->prefabs = ts_xmalloc((size_t)m->nprefabs * sizeof(ts_prefab)); memcpy(s->prefabs, m->prefabs, (size_t)m->nprefabs * sizeof(ts_prefab)); }
  if (m->nbuildings) { s->buildings = ts_xmalloc((size_t)m->nbuildings * sizeof(ts_building)); memcpy(s->buildings, m->buildings, (size_t)m->nbuildings * sizeof(ts_building)); }
  s->nprefabs = m->nprefabs; s->nbuildings = m->nbuildings;
  s->nroads = m->nroads; s->nareas = m->nareas; s->ntrees = m->ntrees;
  s->spawn_pos = m->spawn_pos; s->spawn_yaw = m->spawn_yaw;
}

static void undo_pop(ts_editor *e) {
  if (e->nundo == 0) { set_status(e, "Nichts rueckgaengig zu machen"); return; }
  ts_ed_snapshot *s = &e->undo[--e->nundo];
  ts_map *m = &e->map;
  m->nroads = 0; m->nareas = 0; m->ntrees = 0; m->nprefabs = 0; m->nbuildings = 0;
  for (int i = 0; i < s->nprefabs; i++) TS_ARR_PUSH(m->prefabs, m->nprefabs, m->capprefabs, s->prefabs[i]);
  for (int i = 0; i < s->nbuildings; i++) ts_map_add_building(m, s->buildings[i]);
  for (int i = 0; i < s->nroads; i++) ts_map_add_road(m, s->roads[i]);
  for (int i = 0; i < s->nareas; i++) ts_map_add_area(m, s->areas[i]);
  for (int i = 0; i < s->ntrees; i++) ts_map_add_tree(m, s->trees[i]);
  m->spawn_pos = s->spawn_pos; m->spawn_yaw = s->spawn_yaw;
  snap_free(s);
  m->cache_valid = 0; e->dirty = 1;
  e->sel = SEL_NONE; e->drag = DRAG_NONE; e->npend = 0; e->narea_pts = 0; e->chain_prev = -1;
  set_status(e, "Rueckgaengig");
}

/* ---------------------------------------------------------------- Neue Karte */

void ts_ed_init_map(ts_editor *e) {
  ts_map_free(&e->map);
  ts_map_init(&e->map);
  strcpy(e->map.name, "Neue Karte");
  e->map.spawn_pos = v3(0, 0.6f, 0); e->map.spawn_yaw = 0;
  e->dirty = 1;
}

/* ---------------------------------------------------------------- Snapping */

/* Findet Strassen-Endpunkt nahe (x,z). Liefert Position, Hoehe und Fahrtrichtung "vom Knoten weg". */
static int snap_node(const ts_editor *e, float x, float z, int skip_road, vec3 *pos, float *out_yaw) {
  float best = HANDLE_PX * mpp(e);
  int found = 0;
  for (int i = 0; i < e->map.nroads; i++) {
    if (i == skip_road) continue;
    const ts_road *r = &e->map.roads[i];
    for (int k = 0; k < 2; k++) {
      vec3 p = k ? r->p1 : r->p0;
      float d = hypotf(p.x - x, p.z - z);
      if (d < best) {
        best = d; found = 1; *pos = p;
        *out_yaw = k ? r->yaw1 : wrap_pi(r->yaw0 + TS_PI);
      }
    }
  }
  return found;
}

static int snap_area_corner(const ts_editor *e, float x, float z, int skip_area, vec3 *pos) {
  float best = HANDLE_PX * mpp(e); int found = 0;
  for (int i = 0; i < e->map.nareas; i++) {
    if (i == skip_area) continue;
    for (int k = 0; k < 3; k++) {
      vec3 p = e->map.areas[i].p[k];
      float d = hypotf(p.x - x, p.z - z);
      if (d < best) { best = d; found = 1; *pos = p; }
    }
  }
  return found;
}

/* ---------------------------------------------------------------- Picking */

typedef struct { ts_ed_sel_kind kind; int idx, sub; ts_ed_drag what; float dist; } ts_hit;

static void consider(ts_hit *h, float d, ts_ed_sel_kind k, int idx, int sub, ts_ed_drag what) {
  if (d < h->dist) { h->dist = d; h->kind = k; h->idx = idx; h->sub = sub; h->what = what; }
}

static ts_hit pick(const ts_editor *e, int mx, int my) {
  ts_hit h; memset(&h, 0, sizeof h); h.dist = HANDLE_PX;
  const ts_map *m = &e->map;
  float sx, sy;
  /* Gier-Handles des ausgewaehlten Objekts haben Vorrang */
  if (e->sel == SEL_ROAD && e->sel_idx < m->nroads) {
    const ts_road *r = &m->roads[e->sel_idx];
    for (int k = 0; k < 2; k++) {
      vec3 p = k ? r->p1 : r->p0; float yaw = k ? r->yaw1 : r->yaw0;
      vec3 d = ts_yaw_dir(yaw);
      world_to_screen(e, p.x, p.z, &sx, &sy);
      consider(&h, hypotf(sx + d.x * YAW_HANDLE_PX - mx, sy + d.z * YAW_HANDLE_PX - my), SEL_ROAD, e->sel_idx, k, DRAG_YAW);
    }
  }
  if (e->sel == SEL_SPAWN) {
    vec3 d = ts_yaw_dir(m->spawn_yaw);
    world_to_screen(e, m->spawn_pos.x, m->spawn_pos.z, &sx, &sy);
    consider(&h, hypotf(sx + d.x * YAW_HANDLE_PX - mx, sy + d.z * YAW_HANDLE_PX - my), SEL_SPAWN, 0, 0, DRAG_YAW);
  }
  if (e->sel == SEL_PREFAB && e->sel_idx < m->nprefabs) {
    const ts_prefab *pf = &m->prefabs[e->sel_idx]; vec3 d = ts_yaw_dir(pf->yaw);
    world_to_screen(e, pf->pos.x, pf->pos.z, &sx, &sy);
    consider(&h, hypotf(sx + d.x * YAW_HANDLE_PX - mx, sy + d.z * YAW_HANDLE_PX - my), SEL_PREFAB, e->sel_idx, 0, DRAG_YAW);
  }
  if (e->sel == SEL_BUILDING && e->sel_idx < m->nbuildings) {
    const ts_building *bd = &m->buildings[e->sel_idx]; vec3 d = ts_yaw_dir(bd->yaw);
    world_to_screen(e, bd->pos.x, bd->pos.z, &sx, &sy);
    consider(&h, hypotf(sx + d.x * YAW_HANDLE_PX - mx, sy + d.z * YAW_HANDLE_PX - my), SEL_BUILDING, e->sel_idx, 0, DRAG_YAW);
  }
  if (h.kind != SEL_NONE) return h;
  h.dist = HANDLE_PX;
  for (int i = 0; i < m->nprefabs; i++) {
    world_to_screen(e, m->prefabs[i].pos.x, m->prefabs[i].pos.z, &sx, &sy);
    consider(&h, hypotf(sx - mx, sy - my), SEL_PREFAB, i, 0, DRAG_POS);
  }
  for (int i = 0; i < m->nbuildings; i++) {
    world_to_screen(e, m->buildings[i].pos.x, m->buildings[i].pos.z, &sx, &sy);
    consider(&h, hypotf(sx - mx, sy - my), SEL_BUILDING, i, 0, DRAG_POS);
  }
  for (int i = 0; i < m->nroads; i++) {
    const ts_road *r = &m->roads[i];
    if (r->prefab) continue;
    for (int k = 0; k < 2; k++) {
      vec3 p = k ? r->p1 : r->p0;
      world_to_screen(e, p.x, p.z, &sx, &sy);
      consider(&h, hypotf(sx - mx, sy - my), SEL_ROAD, i, k, DRAG_POS);
    }
  }
  for (int i = 0; i < m->nareas; i++)
    for (int k = 0; k < 3; k++) {
      world_to_screen(e, m->areas[i].p[k].x, m->areas[i].p[k].z, &sx, &sy);
      consider(&h, hypotf(sx - mx, sy - my), SEL_AREA, i, k, DRAG_POS);
    }
  for (int i = 0; i < m->ntrees; i++) {
    world_to_screen(e, m->trees[i].pos.x, m->trees[i].pos.z, &sx, &sy);
    consider(&h, hypotf(sx - mx, sy - my), SEL_TREE, i, -1, DRAG_POS);
  }
  world_to_screen(e, m->spawn_pos.x, m->spawn_pos.z, &sx, &sy);
  consider(&h, hypotf(sx - mx, sy - my), SEL_SPAWN, 0, -1, DRAG_POS);
  if (h.kind != SEL_NONE) return h;

  /* Strassenkoerper */
  float wx, wz; ts_ed_screen_to_world(e, mx, my, &wx, &wz);
  float bestd = 1e9f; int besti = -1;
  for (int i = 0; i < m->nroads; i++) {
    const ts_road *r = &m->roads[i];
    hermite3 hc = ts_road_curve(r);
    vec3 prev = hc.p0;
    for (int s = 1; s <= 24; s++) {
      vec3 p = hermite_eval(&hc, (float)s / 24.0f);
      float ax = p.x - prev.x, az = p.z - prev.z;
      float l2 = ax * ax + az * az;
      float t = l2 > 1e-6f ? ts_clampf(((wx - prev.x) * ax + (wz - prev.z) * az) / l2, 0, 1) : 0;
      float d = hypotf(prev.x + ax * t - wx, prev.z + az * t - wz);
      float lim = fmaxf(r->width * 0.5f, 6.0f * mpp(e));
      if (d < lim && d < bestd) { bestd = d; besti = i; }
      prev = p;
    }
  }
  if (besti >= 0) {
    if (m->roads[besti].prefab) { h.kind = SEL_PREFAB; h.idx = m->roads[besti].prefab - 1; h.sub = 0; h.what = DRAG_BODY; return h; }
    h.kind = SEL_ROAD; h.idx = besti; h.sub = -1; h.what = DRAG_BODY; return h;
  }
  for (int i = 0; i < m->nbuildings; i++) {    /* Haus-Grundflaeche */
    const ts_building *bd = &m->buildings[i];
    float dx = wx - bd->pos.x, dz = wz - bd->pos.z, s = sinf(bd->yaw), c = cosf(bd->yaw);
    float lx = dx * c - dz * s, lz = dx * s + dz * c;
    if (fabsf(lx) <= bd->w * 0.5f && fabsf(lz) <= bd->d * 0.5f) { h.kind = SEL_BUILDING; h.idx = i; h.sub = 0; h.what = DRAG_BODY; return h; }
  }
  /* Flaechen */
  for (int i = m->nareas - 1; i >= 0; i--) {
    const ts_area *a = &m->areas[i];
    float d1 = (wx - a->p[1].x) * (a->p[0].z - a->p[1].z) - (a->p[0].x - a->p[1].x) * (wz - a->p[1].z);
    float d2 = (wx - a->p[2].x) * (a->p[1].z - a->p[2].z) - (a->p[1].x - a->p[2].x) * (wz - a->p[2].z);
    float d3 = (wx - a->p[0].x) * (a->p[2].z - a->p[0].z) - (a->p[2].x - a->p[0].x) * (wz - a->p[0].z);
    int neg = (d1 < 0) || (d2 < 0) || (d3 < 0), pos = (d1 > 0) || (d2 > 0) || (d3 > 0);
    if (!(neg && pos)) { h.kind = SEL_AREA; h.idx = i; h.sub = -1; h.what = DRAG_BODY; return h; }
  }
  h.kind = SEL_NONE;
  return h;
}

/* ---------------------------------------------------------------- Handle setzen */

static float seg_yaw(vec3 a, vec3 b) { return atan2f(b.x - a.x, b.z - a.z); }

static void apply_drag_pos(ts_editor *e, float wx, float wz) {
  ts_map *m = &e->map;
  switch (e->sel) {
    case SEL_ROAD: {
      ts_road *r = &m->roads[e->sel_idx];
      vec3 *p = e->sel_sub ? &r->p1 : &r->p0;
      float *yaw = e->sel_sub ? &r->yaw1 : &r->yaw0;
      vec3 sp; float sy;
      if (snap_node(e, wx, wz, e->sel_idx, &sp, &sy)) {
        *p = sp;
        *yaw = e->sel_sub ? wrap_pi(sy + TS_PI) : sy;
      } else { p->x = wx; p->z = wz; }
      break; }
    case SEL_AREA: {
      ts_area *a = &m->areas[e->sel_idx];
      vec3 sp;
      if (snap_area_corner(e, wx, wz, e->sel_idx, &sp)) a->p[e->sel_sub] = sp;
      else { a->p[e->sel_sub].x = wx; a->p[e->sel_sub].z = wz; }
      break; }
    case SEL_TREE: m->trees[e->sel_idx].pos.x = wx; m->trees[e->sel_idx].pos.z = wz; break;
    case SEL_SPAWN: m->spawn_pos.x = wx; m->spawn_pos.z = wz; break;
    case SEL_PREFAB: {
      ts_prefab *pf = &m->prefabs[e->sel_idx];
      pf->pos.x = wx; pf->pos.z = wz;
      float bd = HANDLE_PX * mpp(e);                    /* Einrasten am Ausgang eines anderen Prefabs */
      for (int i = 0; i < m->nprefabs; i++) {
        if (i == e->sel_idx) continue;
        vec3 xp; float xy; ts_prefab_exit(&m->prefabs[i], &xp, &xy);
        float d = hypotf(xp.x - wx, xp.z - wz);
        if (d < bd) { bd = d; pf->pos = xp; pf->yaw = xy; }
      }
      ts_map_regen_prefabs(m);
      break; }
    case SEL_BUILDING: m->buildings[e->sel_idx].pos.x = wx; m->buildings[e->sel_idx].pos.z = wz; break;
    default: break;
  }
}

static void apply_drag_body(ts_editor *e, float wx, float wz) {
  float dx = wx - e->drag_wx, dz = wz - e->drag_wz;
  e->drag_wx = wx; e->drag_wz = wz;
  ts_map *m = &e->map;
  if (e->sel == SEL_ROAD) { ts_road *r = &m->roads[e->sel_idx]; r->p0.x += dx; r->p0.z += dz; r->p1.x += dx; r->p1.z += dz; }
  else if (e->sel == SEL_AREA) { ts_area *a = &m->areas[e->sel_idx]; for (int k = 0; k < 3; k++) { a->p[k].x += dx; a->p[k].z += dz; } }
  else if (e->sel == SEL_PREFAB) { m->prefabs[e->sel_idx].pos.x += dx; m->prefabs[e->sel_idx].pos.z += dz; ts_map_regen_prefabs(m); }
  else if (e->sel == SEL_BUILDING) { m->buildings[e->sel_idx].pos.x += dx; m->buildings[e->sel_idx].pos.z += dz; }
}

static void apply_drag_yaw(ts_editor *e, float wx, float wz) {
  ts_map *m = &e->map;
  if (e->sel == SEL_ROAD) {
    ts_road *r = &m->roads[e->sel_idx];
    vec3 p = e->sel_sub ? r->p1 : r->p0;
    if (hypotf(wx - p.x, wz - p.z) < 0.2f) return;
    (e->sel_sub ? &r->yaw1 : &r->yaw0)[0] = atan2f(wx - p.x, wz - p.z);
  } else if (e->sel == SEL_SPAWN) {
    if (hypotf(wx - m->spawn_pos.x, wz - m->spawn_pos.z) < 0.2f) return;
    m->spawn_yaw = atan2f(wx - m->spawn_pos.x, wz - m->spawn_pos.z);
  } else if (e->sel == SEL_PREFAB && e->sel_idx < m->nprefabs) {
    ts_prefab *pf = &m->prefabs[e->sel_idx];
    if (hypotf(wx - pf->pos.x, wz - pf->pos.z) < 0.5f) return;
    pf->yaw = atan2f(wx - pf->pos.x, wz - pf->pos.z);
    ts_map_regen_prefabs(m);
  } else if (e->sel == SEL_BUILDING && e->sel_idx < m->nbuildings) {
    ts_building *bd = &m->buildings[e->sel_idx];
    if (hypotf(wx - bd->pos.x, wz - bd->pos.z) < 0.5f) return;
    bd->yaw = atan2f(wx - bd->pos.x, wz - bd->pos.z);
  }
}

/* ---------------------------------------------------------------- Maus */

void ts_ed_cancel(ts_editor *e) {
  if (e->npend || e->narea_pts) { e->npend = 0; e->narea_pts = 0; e->chain_prev = -1; return; }
  if (e->tool != TOOL_SELECT) { e->tool = TOOL_SELECT; return; }
  e->sel = SEL_NONE;
}

static float ground_y(ts_editor *e, float x, float z) {
  (void)e; (void)x; (void)z;
  return 0.0f;
}

static void click_road_tool(ts_editor *e, float wx, float wz) {
  vec3 pos = v3(wx, ground_y(e, wx, wz), wz);
  float nyaw = 0; int has = snap_node(e, wx, wz, -1, &pos, &nyaw);
  if (!e->npend) {
    e->npend = 1; e->pend_pos = pos; e->pend_yaw = nyaw; e->pend_has_yaw = has; e->chain_prev = -1;
    return;
  }
  if (hypotf(pos.x - e->pend_pos.x, pos.z - e->pend_pos.z) < 2.0f) return;
  undo_push(e);
  float dir = seg_yaw(e->pend_pos, pos);
  float y0 = e->pend_has_yaw ? e->pend_yaw : dir;
  float y1 = has ? wrap_pi(nyaw + TS_PI) : dir;
  /* Kette: gemeinsamer Knoten mit dem vorigen Segment -> gemittelte Richtung (glatte Kurve) */
  if (e->chain_prev >= 0 && e->chain_prev < e->map.nroads && !e->pend_has_yaw) {
    ts_road *pr = &e->map.roads[e->chain_prev];
    vec3 a = ts_yaw_dir(pr->yaw1), b = ts_yaw_dir(dir);
    float avg = atan2f(a.x + b.x, a.z + b.z);
    pr->yaw1 = avg; y0 = avg;
  } else if (e->chain_prev >= 0 && e->chain_prev < e->map.nroads) {
    y0 = e->map.roads[e->chain_prev].yaw1;
  }
  ts_road r = ts_road_default(e->pend_pos, y0, pos, y1);
  int idx = ts_map_add_road(&e->map, r);
  e->sel = SEL_ROAD; e->sel_idx = idx; e->sel_sub = -1;
  e->chain_prev = idx;
  e->pend_pos = pos; e->pend_yaw = y1; e->pend_has_yaw = 0;   /* Kette fortsetzen */
  e->dirty = 1;
}

static void click_area_tool(ts_editor *e, float wx, float wz) {
  vec3 pos = v3(wx, ground_y(e, wx, wz), wz), sp;
  if (snap_area_corner(e, wx, wz, -1, &sp)) pos = sp;
  e->area_pts[e->narea_pts++] = pos;
  if (e->narea_pts == 3) {
    undo_push(e);
    ts_area a; memset(&a, 0, sizeof a);
    for (int k = 0; k < 3; k++) a.p[k] = e->area_pts[k];
    a.type = AREA_FOREST; a.tree_density = 4.0f;
    int idx = ts_map_add_area(&e->map, a);
    e->sel = SEL_AREA; e->sel_idx = idx; e->sel_sub = -1;
    e->narea_pts = 0; e->dirty = 1;
  }
}

void ts_ed_mouse_down(ts_editor *e, int mx, int my) {
  float wx, wz; ts_ed_screen_to_world(e, mx, my, &wx, &wz);
  e->mouse_x = mx; e->mouse_y = my;
  if (e->tool == TOOL_ROAD) { click_road_tool(e, wx, wz); return; }
  if (e->tool == TOOL_AREA) { click_area_tool(e, wx, wz); return; }
  if (e->tool == TOOL_PREFAB) {
    undo_push(e);
    ts_prefab pf; memset(&pf, 0, sizeof pf);
    pf.type = e->new_prefab_type; pf.pos = v3(wx, 0, wz); pf.yaw = e->new_prefab_yaw;
    ts_prefab_defaults(pf.type, &pf.p0, &pf.p1);
    float bd = HANDLE_PX * mpp(e);                       /* an Ausgang eines vorhandenen Prefabs anschliessen */
    for (int i = 0; i < e->map.nprefabs; i++) {
      vec3 xp; float xy; ts_prefab_exit(&e->map.prefabs[i], &xp, &xy);
      float d = hypotf(xp.x - wx, xp.z - wz);
      if (d < bd) { bd = d; pf.pos = xp; pf.yaw = xy; }
    }
    int idx = ts_map_add_prefab(&e->map, pf);
    e->sel = SEL_PREFAB; e->sel_idx = idx; e->sel_sub = 0; e->dirty = 1;
    return;
  }
  if (e->tool == TOOL_BUILDING) {
    undo_push(e);
    ts_building b; memset(&b, 0, sizeof b);
    b.pos = v3(wx, 0, wz); b.yaw = e->new_prefab_yaw; b.w = 10; b.d = 9; b.h = 6; b.roof = 2.5f; b.type = (int)(e->time * 3) % 18;
    int idx = ts_map_add_building(&e->map, b);
    e->sel = SEL_BUILDING; e->sel_idx = idx; e->sel_sub = 0; e->dirty = 1;
    return;
  }
  if (e->tool == TOOL_TREE) {
    undo_push(e);
    ts_tree t; memset(&t, 0, sizeof t);
    t.pos = v3(wx, ground_y(e, wx, wz), wz); t.yaw = (float)(e->time * 7.1); t.type = e->new_tree_type; t.scale = 1.0f;
    int idx = ts_map_add_tree(&e->map, t);
    e->sel = SEL_TREE; e->sel_idx = idx; e->sel_sub = -1; e->dirty = 1;
    return;
  }
  ts_hit h = pick(e, mx, my);
  if (h.kind == SEL_NONE) { e->sel = SEL_NONE; e->drag = DRAG_NONE; return; }
  e->sel = h.kind; e->sel_idx = h.idx; e->sel_sub = h.sub;
  e->drag = h.what; e->drag_wx = wx; e->drag_wz = wz;
  undo_push(e);
}

void ts_ed_mouse_move(ts_editor *e, int mx, int my) {
  e->mouse_x = mx; e->mouse_y = my;
  if (e->drag == DRAG_NONE) return;
  float wx, wz; ts_ed_screen_to_world(e, mx, my, &wx, &wz);
  if (e->drag == DRAG_POS) apply_drag_pos(e, wx, wz);
  else if (e->drag == DRAG_YAW) apply_drag_yaw(e, wx, wz);
  else apply_drag_body(e, wx, wz);
  e->dirty = 1;
}

void ts_ed_mouse_up(ts_editor *e) {
  if (e->drag != DRAG_NONE) e->dirty = 1;
  e->drag = DRAG_NONE;
}

/* Mausrad: Hoehe (Y) des angefassten / ausgewaehlten Punktes aendern */
void ts_ed_wheel(ts_editor *e, int mx, int my, int dy, int fast) {
  if (!dy) return;
  float step = (fast ? 2.0f : 0.25f) * (float)dy;
  ts_map *m = &e->map;
  ts_ed_sel_kind k = e->sel; int idx = e->sel_idx, sub = e->sel_sub;
  if (e->drag == DRAG_NONE) {              /* ohne Drag: Punkt unter dem Mauszeiger */
    ts_hit h = pick(e, mx, my);
    if (h.kind != SEL_NONE && h.what != DRAG_YAW) { k = h.kind; idx = h.idx; sub = h.sub; e->sel = k; e->sel_idx = idx; e->sel_sub = sub; }
  }
  if (k == SEL_NONE) return;
  if (e->time - e->last_wheel_undo > 0.7) { undo_push(e); e->last_wheel_undo = e->time; }
  switch (k) {
    case SEL_ROAD:
      if (idx >= m->nroads) return;
      if (sub == 0) m->roads[idx].p0.y += step; else if (sub == 1) m->roads[idx].p1.y += step;
      else { m->roads[idx].p0.y += step; m->roads[idx].p1.y += step; }
      break;
    case SEL_AREA:
      if (idx >= m->nareas) return;
      if (sub >= 0) m->areas[idx].p[sub].y += step; else for (int c = 0; c < 3; c++) m->areas[idx].p[c].y += step;
      break;
    case SEL_TREE: if (idx < m->ntrees) m->trees[idx].pos.y += step; break;
    case SEL_SPAWN: m->spawn_pos.y += step; break;
    case SEL_PREFAB: if (idx < m->nprefabs) { m->prefabs[idx].pos.y += step; ts_map_regen_prefabs(m); } break;
    case SEL_BUILDING: if (idx < m->nbuildings) m->buildings[idx].pos.y += step; break;
    default: return;
  }
  e->dirty = 1;
}

/* ---------------------------------------------------------------- Attribute / Tasten */

static const char *road_type_name(int t) { static const char *n[] = {"Asphalt", "Schotter", "Erde"}; return n[t % 3]; }
static const char *area_type_name(int t) { static const char *n[] = {"Wiese", "Wald", "Erde", "Kies"}; return n[t % 4]; }
static const char *tree_type_name(int t) { static const char *n[] = {"Kiefer", "Laubbaum"}; return n[t % 2]; }

static void delete_selected(ts_editor *e) {
  ts_map *m = &e->map;
  if (e->sel == SEL_NONE || e->sel == SEL_SPAWN) return;
  undo_push(e);
  if (e->sel == SEL_ROAD && e->sel_idx < m->nroads) ts_map_remove_road(m, e->sel_idx);
  else if (e->sel == SEL_AREA && e->sel_idx < m->nareas) ts_map_remove_area(m, e->sel_idx);
  else if (e->sel == SEL_TREE && e->sel_idx < m->ntrees) ts_map_remove_tree(m, e->sel_idx);
  else if (e->sel == SEL_PREFAB && e->sel_idx < m->nprefabs) ts_map_remove_prefab(m, e->sel_idx);
  else if (e->sel == SEL_BUILDING && e->sel_idx < m->nbuildings) ts_map_remove_building(m, e->sel_idx);
  e->sel = SEL_NONE; e->dirty = 1; e->chain_prev = -1; e->npend = 0;
}

static void attr_keys(ts_editor *e) {
  ts_platform *p = &e->plat;
  ts_map *m = &e->map;
  int fast = p->down[SDL_SCANCODE_LSHIFT] || p->down[SDL_SCANCODE_RSHIFT];
#define KP(sc) (p->pressed[sc])
  int dq = KP(SDL_SCANCODE_Q);
  int d56 = KP(SDL_SCANCODE_6) - KP(SDL_SCANCODE_5);
  if (e->sel == SEL_ROAD && e->sel_idx < m->nroads) {
    ts_road *r = &m->roads[e->sel_idx];
    int chg = dq || d56 || KP(SDL_SCANCODE_1) || KP(SDL_SCANCODE_2) || KP(SDL_SCANCODE_3) || KP(SDL_SCANCODE_4) ||
              KP(SDL_SCANCODE_7) || KP(SDL_SCANCODE_8) || KP(SDL_SCANCODE_X);
    if (chg) undo_push(e);
    if (dq) r->type = (r->type + 1) % ROAD_TYPE_COUNT;
    if (KP(SDL_SCANCODE_1)) r->lanes_fwd = r->lanes_fwd > 0 ? r->lanes_fwd - 1 : 0;
    if (KP(SDL_SCANCODE_2)) r->lanes_fwd = r->lanes_fwd < 3 ? r->lanes_fwd + 1 : 3;
    if (KP(SDL_SCANCODE_3)) r->lanes_back = r->lanes_back > 0 ? r->lanes_back - 1 : 0;
    if (KP(SDL_SCANCODE_4)) r->lanes_back = r->lanes_back < 3 ? r->lanes_back + 1 : 3;
    if (KP(SDL_SCANCODE_1) || KP(SDL_SCANCODE_2) || KP(SDL_SCANCODE_3) || KP(SDL_SCANCODE_4)) {
      int nl = r->lanes_fwd + r->lanes_back;
      if (nl > 0) r->width = TS_LANE_W * (float)nl;     /* Breite folgt der Spurzahl */
    }
    if (d56) r->width = ts_clampf(r->width + d56 * (fast ? 2.0f : 0.5f), 2.0f, 30.0f);
    if (KP(SDL_SCANCODE_7)) r->tension = ts_clampf(r->tension - 0.1f, 0.2f, 3.0f);
    if (KP(SDL_SCANCODE_8)) r->tension = ts_clampf(r->tension + 0.1f, 0.2f, 3.0f);
    if (KP(SDL_SCANCODE_X)) {      /* Richtung umkehren */
      vec3 tp = r->p0; r->p0 = r->p1; r->p1 = tp;
      float ty = wrap_pi(r->yaw0 + TS_PI); r->yaw0 = wrap_pi(r->yaw1 + TS_PI); r->yaw1 = ty;
      int tl = r->lanes_fwd; r->lanes_fwd = r->lanes_back; r->lanes_back = tl;
    }
    if (chg) e->dirty = 1;
  } else if (e->sel == SEL_AREA && e->sel_idx < m->nareas) {
    ts_area *a = &m->areas[e->sel_idx];
    if (dq || d56) undo_push(e);
    if (dq) a->type = (a->type + 1) % AREA_TYPE_COUNT;
    if (d56) a->tree_density = ts_clampf(a->tree_density + d56 * (fast ? 2.0f : 0.5f), 0.0f, 30.0f);
    if (dq || d56) e->dirty = 1;
  } else if (e->sel == SEL_TREE && e->sel_idx < m->ntrees) {
    ts_tree *t = &m->trees[e->sel_idx];
    if (dq || d56) undo_push(e);
    if (dq) { t->type = (t->type + 1) % TREE_TYPE_COUNT; e->new_tree_type = t->type; }
    if (d56) t->scale = ts_clampf(t->scale + d56 * 0.1f, 0.3f, 3.0f);
    if (dq || d56) e->dirty = 1;
  } else if (e->sel == SEL_PREFAB && e->sel_idx < m->nprefabs) {
    ts_prefab *pf = &m->prefabs[e->sel_idx];
    int d78 = KP(SDL_SCANCODE_8) - KP(SDL_SCANCODE_7);
    if (dq || d56 || d78) undo_push(e);
    if (dq) { pf->type = (pf->type + 1) % PF_TYPE_COUNT; ts_prefab_defaults(pf->type, &pf->p0, &pf->p1); e->new_prefab_type = pf->type; }
    if (d56) pf->p0 += d56 * (pf->type == PF_HW_CURVE ? 5.0f : (fast ? 50.0f : 10.0f));
    if (d78 && pf->type == PF_HW_CURVE) pf->p1 = ts_clampf(pf->p1 + d78 * (fast ? 100.0f : 25.0f), 80.0f, 3000.0f);
    if (pf->type == PF_HW_CURVE) pf->p0 = ts_clampf(pf->p0, -180.0f, 180.0f); else if (pf->p0 < 20.0f) pf->p0 = 20.0f;
    if (dq || d56 || d78) { ts_map_regen_prefabs(m); e->dirty = 1; }
  } else if (e->sel == SEL_BUILDING && e->sel_idx < m->nbuildings) {
    ts_building *bd = &m->buildings[e->sel_idx];
    int d12 = KP(SDL_SCANCODE_2) - KP(SDL_SCANCODE_1), d34 = KP(SDL_SCANCODE_4) - KP(SDL_SCANCODE_3), d78 = KP(SDL_SCANCODE_8) - KP(SDL_SCANCODE_7);
    if (dq || d56 || d12 || d34 || d78) undo_push(e);
    if (dq) bd->type = (bd->type + 1) % 18;
    if (d56) bd->w = ts_clampf(bd->w + d56, 3, 60);
    if (d78) bd->d = ts_clampf(bd->d + d78, 3, 60);
    if (d12) bd->h = ts_clampf(bd->h + d12, 2, 60);
    if (d34) bd->roof = ts_clampf(bd->roof + d34 * 0.5f, 0, 8);
    if (dq || d56 || d12 || d34 || d78) e->dirty = 1;
  } else if (dq && e->tool == TOOL_TREE) e->new_tree_type = (e->new_tree_type + 1) % TREE_TYPE_COUNT;
  else if (dq && e->tool == TOOL_PREFAB) e->new_prefab_type = (e->new_prefab_type + 1) % PF_TYPE_COUNT;
#undef KP
}

static void update_keys(ts_editor *e, float dt) {
  ts_platform *p = &e->plat;
  int ctrl = p->down[SDL_SCANCODE_LCTRL] || p->down[SDL_SCANCODE_RCTRL];
  int fast = p->down[SDL_SCANCODE_LSHIFT] || p->down[SDL_SCANCODE_RSHIFT];
  if (ctrl) {
    if (p->pressed[SDL_SCANCODE_S]) { set_status(e, ts_map_save(&e->map, e->path) ? "Gespeichert: %s" : "FEHLER beim Speichern: %s", e->path); }
    if (p->pressed[SDL_SCANCODE_Z]) undo_pop(e);
    if (p->pressed[SDL_SCANCODE_N]) { undo_push(e); ts_ed_init_map(e); e->sel = SEL_NONE; }
  } else {
    if (p->pressed[SDL_SCANCODE_V]) e->tool = TOOL_SELECT;
    if (p->pressed[SDL_SCANCODE_N]) { e->tool = TOOL_ROAD; e->npend = 0; e->chain_prev = -1; }
    if (p->pressed[SDL_SCANCODE_B]) { e->tool = TOOL_AREA; e->narea_pts = 0; }
    if (p->pressed[SDL_SCANCODE_T]) { e->tool = TOOL_TREE; }
    if (p->pressed[SDL_SCANCODE_F]) { e->tool = TOOL_PREFAB; }
    if (p->pressed[SDL_SCANCODE_U]) { e->tool = TOOL_BUILDING; }
    if (p->pressed[SDL_SCANCODE_R]) e->new_prefab_yaw = wrap_pi(e->new_prefab_yaw + 15.0f * TS_DEG2RAD * (fast ? -1.0f : 1.0f));
    if (p->pressed[SDL_SCANCODE_ESCAPE]) ts_ed_cancel(e);
    if (p->pressed[SDL_SCANCODE_DELETE] || p->pressed[SDL_SCANCODE_BACKSPACE]) delete_selected(e);
    if (p->pressed[SDL_SCANCODE_P]) {
      float wx, wz; ts_ed_screen_to_world(e, p->mouse_x, p->mouse_y, &wx, &wz);
      undo_push(e);
      e->map.spawn_pos.x = wx; e->map.spawn_pos.z = wz; e->sel = SEL_SPAWN; e->sel_idx = 0; e->sel_sub = -1; e->dirty = 1;
    }
    if (p->pressed[SDL_SCANCODE_K] && e->sel == SEL_ROAD && e->sel_idx < e->map.nroads) {   /* Strasse am Mauszeiger teilen */
      float wx, wz; ts_ed_screen_to_world(e, p->mouse_x, p->mouse_y, &wx, &wz);
      const ts_road *r = &e->map.roads[e->sel_idx];
      hermite3 hc = ts_road_curve(r);
      float bt = 0.5f, bd = 1e9f;
      for (int s = 1; s < 64; s++) { vec3 q = hermite_eval(&hc, s / 64.0f); float d = hypotf(q.x - wx, q.z - wz); if (d < bd) { bd = d; bt = s / 64.0f; } }
      undo_push(e);
      if (ts_map_split_road(&e->map, e->sel_idx, bt) >= 0) { e->dirty = 1; set_status(e, "Strasse geteilt (Abzweig jetzt am Knoten anschliessen)"); }
      else set_status(e, "Teilen hier nicht moeglich");
    }
    if (p->pressed[SDL_SCANCODE_G]) e->show_grid = !e->show_grid;
    if (p->pressed[SDL_SCANCODE_H]) e->show_help = !e->show_help;
    if (p->pressed[SDL_SCANCODE_Z]) { e->height_view = !e->height_view; }
    if (p->pressed[SDL_SCANCODE_F1]) { e->rs.view_mode = TS_VIEW_TEXTURED; e->height_view = 0; }
    if (p->pressed[SDL_SCANCODE_F2]) { e->rs.view_mode = TS_VIEW_ZBUFFER; e->height_view = 1; }
    if (p->pressed[SDL_SCANCODE_F3]) { e->rs.view_mode = TS_VIEW_WIREFRAME; e->height_view = 0; }
    if (p->pressed[SDL_SCANCODE_F4]) { e->rs.view_mode = TS_VIEW_NORMALS_VIEW; e->height_view = 0; }
    if (p->pressed[SDL_SCANCODE_F5]) { e->rs.view_mode = TS_VIEW_NORMALS_WORLD; e->height_view = 0; }
    if (p->pressed[SDL_SCANCODE_F6]) e->rs.dither = !e->rs.dither;
    if (p->pressed[SDL_SCANCODE_LEFTBRACKET]) e->rs.color_bits = e->rs.color_bits > 1 ? e->rs.color_bits - 1 : 1;
    if (p->pressed[SDL_SCANCODE_RIGHTBRACKET]) e->rs.color_bits = e->rs.color_bits < 8 ? e->rs.color_bits + 1 : 8;
    if (p->pressed[SDL_SCANCODE_F10]) e->quit = 1;
    attr_keys(e);
  }
  if (p->pressed[SDL_SCANCODE_Z] && !ctrl) {
    e->rs.view_mode = e->height_view ? TS_VIEW_ZBUFFER : TS_VIEW_TEXTURED;
  }
  /* Scrollen / Zoomen */
  float sp = mpp(e) * (fast ? 900.0f : 350.0f) * dt;
  if (p->down[SDL_SCANCODE_W] || p->down[SDL_SCANCODE_UP]) e->cz -= sp;
  if (p->down[SDL_SCANCODE_S] && !ctrl) e->cz += sp;
  if (p->down[SDL_SCANCODE_DOWN]) e->cz += sp;
  if (p->down[SDL_SCANCODE_A] || p->down[SDL_SCANCODE_LEFT]) e->cx -= sp;
  if (p->down[SDL_SCANCODE_D] || p->down[SDL_SCANCODE_RIGHT]) e->cx += sp;
  float zf = 1.0f;
  if (p->down[SDL_SCANCODE_EQUALS] || p->down[SDL_SCANCODE_KP_PLUS] || p->down[SDL_SCANCODE_PAGEUP]) zf *= 1.0f - 1.5f * dt;
  if (p->down[SDL_SCANCODE_MINUS] || p->down[SDL_SCANCODE_KP_MINUS] || p->down[SDL_SCANCODE_PAGEDOWN]) zf *= 1.0f + 1.5f * dt;
  e->view_h = ts_clampf(e->view_h * zf, 20.0f, 6000.0f);
}

/* ---------------------------------------------------------------- UI zeichnen */

static void ui_rect(ts_editor *e, float x, float y, float w, float h, float r, float g, float b, float a) {
  if (x + w < 0 || y + h < 0 || x > e->W || y > e->H) return;
  ts_ui_cmd c; memset(&c, 0, sizeof c);
  c.type = TS_UI_RECT; c.x = x; c.y = y; c.w = w; c.h = h; c.r = r; c.g = g; c.b = b; c.a = a;
  TS_ARR_PUSH(e->ui, e->nui, e->capui, c);
}
static void ui_text(ts_editor *e, float x, float y, float r, float g, float b, const char *fmt, ...) {
  if (!e->uitext) { e->uitext_cap = 64 * 1024; e->uitext = ts_xmalloc(e->uitext_cap); }
  char tmp[512];
  va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
  size_t n = strlen(tmp) + 1;
  if (e->uitext_len + n > e->uitext_cap) return;
  char *p = e->uitext + e->uitext_len; memcpy(p, tmp, n); e->uitext_len += n;
  ts_ui_cmd c; memset(&c, 0, sizeof c);
  c.type = TS_UI_TEXT; c.x = x; c.y = y; c.r = r; c.g = g; c.b = b; c.a = 1; c.text = p; c.scale = 1;
  TS_ARR_PUSH(e->ui, e->nui, e->capui, c);
}
static void ui_line(ts_editor *e, float x0, float y0, float x1, float y1, float th, float r, float g, float b, float a) {
  float dx = x1 - x0, dy = y1 - y0, len = hypotf(dx, dy);
  if (len > 20000.0f) return;
  int n = (int)(len / (th > 1 ? th : 1)) + 1;
  for (int i = 0; i <= n; i++) {
    float t = (float)i / (float)n;
    ui_rect(e, x0 + dx * t - th * 0.5f, y0 + dy * t - th * 0.5f, th, th, r, g, b, a);
  }
}
static void ui_handle(ts_editor *e, float sx, float sy, float sz, float r, float g, float b, int selected) {
  if (selected) ui_rect(e, sx - sz * 0.5f - 2, sy - sz * 0.5f - 2, sz + 4, sz + 4, 1, 1, 1, 1);
  ui_rect(e, sx - sz * 0.5f, sy - sz * 0.5f, sz, sz, r, g, b, 1);
}

static void draw_grid(ts_editor *e) {
  float m = mpp(e);
  float spacing = 10.0f;
  static const float steps[] = {10, 20, 50, 100, 200, 500, 1000, 2000};
  for (int i = 0; i < 8; i++) { spacing = steps[i]; if (spacing / m >= 24.0f) break; }
  float x0 = e->cx - e->W * 0.5f * m, x1 = e->cx + e->W * 0.5f * m;
  float z0 = e->cz - e->H * 0.5f * m, z1 = e->cz + e->H * 0.5f * m;
  for (float x = floorf(x0 / spacing) * spacing; x <= x1; x += spacing) {
    float sx, sy; world_to_screen(e, x, 0, &sx, &sy);
    int major = fabsf(fmodf(x, spacing * 5)) < 0.01f;
    ui_rect(e, sx, 0, 1, (float)e->H, 1, 1, 1, major ? 0.30f : 0.12f);
  }
  for (float z = floorf(z0 / spacing) * spacing; z <= z1; z += spacing) {
    float sx, sy; world_to_screen(e, 0, z, &sx, &sy);
    int major = fabsf(fmodf(z, spacing * 5)) < 0.01f;
    ui_rect(e, 0, sy, (float)e->W, 1, 1, 1, 1, major ? 0.30f : 0.12f);
  }
  ui_text(e, (float)e->W - 130, (float)e->H - 14, 1, 1, 1, "Raster %.0f m", spacing);
}

static void draw_overlay(ts_editor *e) {
  ts_map *m = &e->map;
  e->nui = 0; e->uitext_len = 0;
  if (e->show_grid) draw_grid(e);
  float sx, sy, sx2, sy2;
  /* Flaechenumrisse */
  for (int i = 0; i < m->nareas; i++) {
    const ts_area *a = &m->areas[i];
    int sel = (e->sel == SEL_AREA && e->sel_idx == i);
    for (int k = 0; k < 3; k++) {
      world_to_screen(e, a->p[k].x, a->p[k].z, &sx, &sy);
      world_to_screen(e, a->p[(k + 1) % 3].x, a->p[(k + 1) % 3].z, &sx2, &sy2);
      ui_line(e, sx, sy, sx2, sy2, 2, sel ? 1.0f : 0.8f, sel ? 0.8f : 0.3f, sel ? 0.2f : 0.9f, 0.9f);
    }
  }
  /* Strassen: Mittellinie + Richtungspfeil */
  for (int i = 0; i < m->nroads; i++) {
    const ts_road *r = &m->roads[i];
    int sel = (e->sel == SEL_ROAD && e->sel_idx == i);
    hermite3 hc = ts_road_curve(r);
    float len = hermite_length(&hc, 16);
    float spx = len / mpp(e);
    int n = (int)ts_clampf(spx / 4.0f, 8, 160);
    vec3 prev = hc.p0;
    for (int s = 1; s <= n; s++) {
      vec3 p = hermite_eval(&hc, (float)s / n);
      world_to_screen(e, prev.x, prev.z, &sx, &sy); world_to_screen(e, p.x, p.z, &sx2, &sy2);
      ui_line(e, sx, sy, sx2, sy2, sel ? 3.0f : 2.0f, sel ? 1.0f : 1.0f, sel ? 0.55f : 0.9f, sel ? 0.1f : 0.1f, sel ? 0.95f : 0.6f);
      prev = p;
      if (s == n / 2) {   /* Richtungspfeil in der Mitte */
        vec3 tg = v3_norm(hermite_tangent(&hc, (float)s / n));
        float ax = tg.x, az = tg.z;
        ui_line(e, sx2, sy2, sx2 - (ax * 0.8f - az * 0.5f) * 10, sy2 - (az * 0.8f + ax * 0.5f) * 10, 2, 1, 1, 0.3f, 0.9f);
        ui_line(e, sx2, sy2, sx2 - (ax * 0.8f + az * 0.5f) * 10, sy2 - (az * 0.8f - ax * 0.5f) * 10, 2, 1, 1, 0.3f, 0.9f);
      }
    }
  }
  /* Handles */
  for (int i = 0; i < m->nroads; i++) {
    const ts_road *r = &m->roads[i];
    if (r->prefab) continue;
    for (int k = 0; k < 2; k++) {
      vec3 p = k ? r->p1 : r->p0;
      world_to_screen(e, p.x, p.z, &sx, &sy);
      int sel = (e->sel == SEL_ROAD && e->sel_idx == i && e->sel_sub == k);
      ui_handle(e, sx, sy, 9, k ? 0.9f : 0.2f, k ? 0.2f : 0.9f, 0.2f, sel);
      if (e->sel == SEL_ROAD && e->sel_idx == i) {
        vec3 d = ts_yaw_dir(k ? r->yaw1 : r->yaw0);
        ui_line(e, sx, sy, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 1, 0.3f, 0.9f, 1, 0.9f);
        ui_handle(e, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 8, 0.3f, 0.9f, 1.0f, 0);
      }
      if (e->sel == SEL_ROAD && e->sel_idx == i && (e->sel_sub == k || e->sel_sub < 0))
        ui_text(e, sx + 8, sy + 6, 1, 1, 0.7f, "y=%.2f", p.y);
    }
  }
  for (int i = 0; i < m->nareas; i++)
    for (int k = 0; k < 3; k++) {
      world_to_screen(e, m->areas[i].p[k].x, m->areas[i].p[k].z, &sx, &sy);
      int sel = (e->sel == SEL_AREA && e->sel_idx == i && e->sel_sub == k);
      ui_handle(e, sx, sy, 9, 0.8f, 0.3f, 0.9f, sel);
      if (e->sel == SEL_AREA && e->sel_idx == i) ui_text(e, sx + 8, sy + 6, 1, 0.9f, 1, "y=%.2f", m->areas[i].p[k].y);
    }
  for (int i = 0; i < m->nprefabs; i++) {                 /* Prefabs: Ursprung (gruen), Ausgang (rot) */
    const ts_prefab *pf = &m->prefabs[i];
    int sel = (e->sel == SEL_PREFAB && e->sel_idx == i);
    world_to_screen(e, pf->pos.x, pf->pos.z, &sx, &sy);
    ui_handle(e, sx, sy, sel ? 13 : 10, 0.2f, 0.9f, 0.9f, sel);
    if (sel) {
      vec3 d = ts_yaw_dir(pf->yaw);
      ui_line(e, sx, sy, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 1, 0.3f, 0.9f, 1, 0.9f);
      ui_handle(e, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 8, 0.3f, 0.9f, 1.0f, 0);
      vec3 xp; float xy; ts_prefab_exit(pf, &xp, &xy);
      world_to_screen(e, xp.x, xp.z, &sx2, &sy2);
      ui_handle(e, sx2, sy2, 8, 0.9f, 0.2f, 0.2f, 0);
      ui_text(e, sx + 10, sy + 8, 0.7f, 1, 1, "%s", ts_prefab_name(pf->type));
    }
  }
  for (int i = 0; i < m->nbuildings; i++) {               /* Haeuser: Grundrissrahmen */
    const ts_building *bd = &m->buildings[i];
    int sel = (e->sel == SEL_BUILDING && e->sel_idx == i);
    if (!sel && mpp(e) > 3.0f) continue;                  /* weit herausgezoomt nicht zeichnen */
    float s = sinf(bd->yaw), c = cosf(bd->yaw), hw = bd->w * 0.5f, hd = bd->d * 0.5f;
    float cxs[4] = {-hw, hw, hw, -hw}, czs[4] = {-hd, -hd, hd, hd};
    float px[4], py[4];
    for (int k = 0; k < 4; k++) world_to_screen(e, bd->pos.x + cxs[k] * c + czs[k] * s, bd->pos.z - cxs[k] * s + czs[k] * c, &px[k], &py[k]);
    for (int k = 0; k < 4; k++) ui_line(e, px[k], py[k], px[(k + 1) % 4], py[(k + 1) % 4], 1, sel ? 1.0f : 0.6f, sel ? 0.8f : 0.5f, sel ? 0.2f : 0.5f, 0.9f);
    if (sel) {
      world_to_screen(e, bd->pos.x, bd->pos.z, &sx, &sy);
      vec3 d = ts_yaw_dir(bd->yaw);
      ui_handle(e, sx, sy, 9, 1, 0.8f, 0.2f, 1);
      ui_line(e, sx, sy, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 1, 1, 0.8f, 0.2f, 0.9f);
      ui_handle(e, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 8, 0.3f, 0.9f, 1.0f, 0);
    }
  }
  for (int i = 0; i < m->ntrees; i++) {
    world_to_screen(e, m->trees[i].pos.x, m->trees[i].pos.z, &sx, &sy);
    ui_handle(e, sx, sy, 6, 0.1f, 0.5f, 0.1f, e->sel == SEL_TREE && e->sel_idx == i);
  }
  world_to_screen(e, m->spawn_pos.x, m->spawn_pos.z, &sx, &sy);
  ui_handle(e, sx, sy, 12, 0.2f, 0.4f, 1.0f, e->sel == SEL_SPAWN);
  {
    vec3 d = ts_yaw_dir(m->spawn_yaw);
    ui_line(e, sx, sy, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 2, 0.4f, 0.6f, 1, 1);
    if (e->sel == SEL_SPAWN) ui_handle(e, sx + d.x * YAW_HANDLE_PX, sy + d.z * YAW_HANDLE_PX, 8, 0.3f, 0.9f, 1, 0);
    ui_text(e, sx + 10, sy - 14, 0.6f, 0.8f, 1, "START");
  }
  /* Vorschau Erstellwerkzeuge */
  float wx, wz; ts_ed_screen_to_world(e, e->mouse_x, e->mouse_y, &wx, &wz);
  if (e->tool == TOOL_ROAD && e->npend) {
    world_to_screen(e, e->pend_pos.x, e->pend_pos.z, &sx, &sy);
    ui_line(e, sx, sy, (float)e->mouse_x, (float)e->mouse_y, 2, 1, 1, 1, 0.7f);
    ui_handle(e, sx, sy, 9, 1, 1, 1, 0);
  }
  if (e->tool == TOOL_AREA) {
    for (int k = 0; k < e->narea_pts; k++) {
      world_to_screen(e, e->area_pts[k].x, e->area_pts[k].z, &sx, &sy);
      ui_handle(e, sx, sy, 9, 1, 1, 1, 0);
      float tx = (float)e->mouse_x, ty = (float)e->mouse_y;
      if (k + 1 < e->narea_pts) world_to_screen(e, e->area_pts[k + 1].x, e->area_pts[k + 1].z, &tx, &ty);
      ui_line(e, sx, sy, tx, ty, 2, 1, 1, 1, 0.7f);
      if (k == e->narea_pts - 1 && e->narea_pts == 2) {
        float ax, ay; world_to_screen(e, e->area_pts[0].x, e->area_pts[0].z, &ax, &ay);
        ui_line(e, (float)e->mouse_x, (float)e->mouse_y, ax, ay, 2, 1, 1, 1, 0.5f);
      }
    }
  }
  ui_rect(e, (float)e->mouse_x - 4, (float)e->mouse_y, 9, 1, 1, 1, 1, 0.8f);
  ui_rect(e, (float)e->mouse_x, (float)e->mouse_y - 4, 1, 9, 1, 1, 1, 0.8f);

  /* Kopfzeile / Attribute */
  static const char *tool_names[] = {"Auswahl (V)", "Strasse setzen (N)", "Flaeche setzen (B)", "Baum setzen (T)", "Prefab setzen (F)", "Haus setzen (U)"};
  ui_rect(e, 0, 0, (float)e->W, 40, 0, 0, 0, 0.6f);
  ui_text(e, 8, 6, 1, 1, 0.3f, "EDITOR  Werkzeug: %s   Karte: %s   [%s]", tool_names[e->tool], m->name, e->path);
  char info[200] = "";
  if (e->sel == SEL_ROAD && e->sel_idx < m->nroads) {
    const ts_road *r = &m->roads[e->sel_idx];
    snprintf(info, sizeof info, "Strasse #%d: %s  Breite %.1f m  Spuren %d>/<%d  Spannung %.1f  Laenge ~%.0f m",
             e->sel_idx, road_type_name(r->type), r->width, r->lanes_fwd, r->lanes_back, r->tension,
             v3_len(v3_sub(r->p1, r->p0)));
  } else if (e->sel == SEL_AREA && e->sel_idx < m->nareas) {
    const ts_area *a = &m->areas[e->sel_idx];
    snprintf(info, sizeof info, "Flaeche #%d: %s  Baumdichte %.1f /100m2", e->sel_idx, area_type_name(a->type), a->tree_density);
  } else if (e->sel == SEL_TREE && e->sel_idx < m->ntrees) {
    const ts_tree *t = &m->trees[e->sel_idx];
    snprintf(info, sizeof info, "Baum #%d: %s  Skalierung %.1f", e->sel_idx, tree_type_name(t->type), t->scale);
  } else if (e->sel == SEL_PREFAB && e->sel_idx < m->nprefabs) {
    const ts_prefab *pf = &m->prefabs[e->sel_idx];
    if (pf->type == PF_HW_CURVE) snprintf(info, sizeof info, "Prefab #%d: %s  Winkel %.0f deg  Radius %.0f m  y=%.1f   [Q Typ | 5/6 Winkel | 7/8 Radius | Ziehen = Verschieben/Anschliessen | blau = Drehen]", e->sel_idx, ts_prefab_name(pf->type), pf->p0, pf->p1, pf->pos.y);
    else snprintf(info, sizeof info, "Prefab #%d: %s  Laenge %.0f m  y=%.1f   [Q Typ | 5/6 Laenge | Ziehen = Verschieben/Anschliessen | blau = Drehen]", e->sel_idx, ts_prefab_name(pf->type), pf->p0, pf->pos.y);
  } else if (e->sel == SEL_BUILDING && e->sel_idx < m->nbuildings) {
    const ts_building *bd = &m->buildings[e->sel_idx];
    snprintf(info, sizeof info, "Haus #%d: Typ %d  %.0f x %.0f m  Hoehe %.0f  Dach %.1f   [Q Farbe | 5/6 Breite | 7/8 Tiefe | 1/2 Hoehe | 3/4 Dach]", e->sel_idx, bd->type, bd->w, bd->d, bd->h, bd->roof);
  } else if (e->tool == TOOL_PREFAB) {
    snprintf(info, sizeof info, "Neues Prefab: %s  Drehung %.0f deg  [Q Typ | R drehen (Shift: zurueck) | Klick nahe Ausgang (rot) rastet an]", ts_prefab_name(e->new_prefab_type), e->new_prefab_yaw / TS_DEG2RAD);
  } else if (e->tool == TOOL_BUILDING) {
    snprintf(info, sizeof info, "Neues Haus  Drehung %.0f deg  [R drehen]", e->new_prefab_yaw / TS_DEG2RAD);
  } else if (e->sel == SEL_SPAWN) {
    snprintf(info, sizeof info, "Startpunkt: x %.1f y %.2f z %.1f  Gier %.0f deg", m->spawn_pos.x, m->spawn_pos.y, m->spawn_pos.z, m->spawn_yaw / TS_DEG2RAD);
  } else if (e->tool == TOOL_TREE) snprintf(info, sizeof info, "Neuer Baum: %s  (Q wechselt)", tree_type_name(e->new_tree_type));
  else snprintf(info, sizeof info, "%d Strassen, %d Flaechen, %d Baeume", m->nroads, m->nareas, m->ntrees);
  ui_text(e, 8, 22, 0.9f, 0.9f, 0.9f, "%s", info);
  ui_text(e, (float)e->W - 250, 6, 0.8f, 0.9f, 1, "x %.1f  z %.1f  Ansicht %.0f m", wx, wz, e->view_h);
  if (e->height_view) ui_text(e, (float)e->W - 330, (float)e->H - 76, 1, 1, 0.5f, "Hoehenansicht: hell=%.1f m  dunkel=%.1f m", e->hmax, e->hmin);
  if (e->show_help) {
    float hh = 56;
    ui_rect(e, 0, (float)e->H - hh, (float)e->W, hh, 0, 0, 0, 0.6f);
    ui_text(e, 8, (float)e->H - hh + 4, 0.8f, 0.8f, 0.8f, "Links: waehlen/ziehen (Handle=Punkt, blau=Drehung, Flaeche=Verschieben) | Mausrad: Hoehe Y (Shift x8) | WASD/Pfeile scrollen | +/- Zoom");
    ui_text(e, 8, (float)e->H - hh + 18, 0.8f, 0.8f, 0.8f, "Attribute: Q Typ | 1/2 3/4 Spuren | 5/6 Breite/Dichte/Groesse | 7/8 Spannung | X Richtung umkehren | K Strasse teilen (Kreuzung) | V Auswahl  N Strasse  B Flaeche  T Baum  F Prefab (Autobahn)  U Haus  R Drehung  P Startpunkt  Entf loeschen  Strg+Z Undo  Strg+S speichern  Strg+N neu");
    ui_text(e, 8, (float)e->H - hh + 32, 0.8f, 0.8f, 0.8f, "Z/F2 Hoehenansicht (Z-Buffer)  F1 Textur  F3 Draht  F4/F5 Normalen  F6 Dither  [ ] Bits  G Raster  H Hilfe  F10 Ende");
  }
  if (e->time < e->status_time) {
    ui_rect(e, (float)e->W * 0.5f - 200, 48, 400, 18, 0, 0, 0, 0.7f);
    ui_text(e, (float)e->W * 0.5f - 190, 52, 1, 1, 0.5f, "%s", e->status);
  }
}

/* ---------------------------------------------------------------- Hauptschleife */

static void rebuild(ts_editor *e) {
  ts_map *m = &e->map;
  ts_map_update_cache(m);
  ts_map_render_build(&e->mr, m, e->be, e->rd);
  float lo = 1e9f, hi = -1e9f;
  for (int i = 0; i < m->nroads; i++) { float a = m->roads[i].p0.y, b = m->roads[i].p1.y; lo = fminf(lo, fminf(a, b)); hi = fmaxf(hi, fmaxf(a, b)); }
  for (int i = 0; i < m->nareas; i++) for (int k = 0; k < 3; k++) { lo = fminf(lo, m->areas[i].p[k].y); hi = fmaxf(hi, m->areas[i].p[k].y); }
  if (lo > hi) { lo = 0; hi = 1; }
  lo = fminf(lo, 0.0f) - 1.0f; hi += 1.0f;
  if (hi - lo < 4.0f) hi = lo + 4.0f;
  e->hmin = lo; e->hmax = hi;
  e->rs.zbuf_min_h = lo; e->rs.zbuf_max_h = hi;
  e->dirty = 0; e->last_build = e->time;
}

int ts_editor_main(int argc, char **argv) {
  ts_editor *e = ts_xcalloc(1, sizeof *e);
  const char *backend = "software", *shot = NULL, *test = NULL;
  int frames = 0, opt_demo = 0, opt_view = -1, win_w = 1280, win_h = 720;
  strcpy(e->path, "maps/edit.map");
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--backend") && i + 1 < argc) backend = argv[++i];
    else if (!strcmp(argv[i], "--frames") && i + 1 < argc) frames = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--shot") && i + 1 < argc) shot = argv[++i];
    else if (!strcmp(argv[i], "--view") && i + 1 < argc) opt_view = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--demo")) opt_demo = 1;
    else if (!strcmp(argv[i], "--ed-test")) test = "1";
    else if (!strcmp(argv[i], "--map") && i + 1 < argc) strncpy(e->path, argv[++i], sizeof e->path - 1);
    else if (!strcmp(argv[i], "--size") && i + 2 < argc) { win_w = atoi(argv[++i]); win_h = atoi(argv[++i]); }
  }
  e->be = ts_render_find_backend(backend);
  if (!e->be) e->be = &ts_backend_software;
  if (!platform_init(&e->plat, "TruckSim Editor", win_w, win_h, e->be->sdl_window_flags)) return 1;
  e->rd = e->be->create(e->plat.win, e->plat.width, e->plat.height);
  if (!e->rd) { fprintf(stderr, "Renderer-Fehler\n"); return 1; }
  e->W = e->plat.width; e->H = e->plat.height;

  ts_map_init(&e->map);
  if (opt_demo) { ts_map_make_demo(&e->map); }
  else if (!ts_map_load(&e->map, e->path)) { ts_ed_init_map(e); fprintf(stderr, "Neue Karte (%s existiert nicht)\n", e->path); }
  e->rs = ts_render_default_settings();
  e->rs.auto_exposure = 0; e->rs.exposure = 1.0f;
  if (opt_view >= 0 && opt_view < TS_VIEW_COUNT) { e->rs.view_mode = (ts_view_mode)opt_view; e->height_view = (opt_view == TS_VIEW_ZBUFFER); }
  e->rs.zbuf_height_mode = 1;
  e->view_h = 500.0f; e->cx = e->map.spawn_pos.x + 100; e->cz = e->map.spawn_pos.z + 100;
  e->show_help = 1; e->show_grid = 1; e->chain_prev = -1;
  if (opt_demo) { e->cx = 120; e->cz = 80; e->view_h = 420; }

  if (test) {   /* skriptgesteuerter Selbsttest ohne Eingabegeraet */
    ts_ed_init_map(e); e->cx = 60; e->cz = 40; e->view_h = 220;
    int W = e->W, H = e->H; (void)W; (void)H;
    float pts[][2] = {{0, 0}, {60, 20}, {110, 80}, {110, 140}};
    e->tool = TOOL_ROAD;
    for (int i = 0; i < 4; i++) { float sx, sy; world_to_screen(e, pts[i][0], pts[i][1], &sx, &sy); ts_ed_mouse_down(e, (int)sx, (int)sy); ts_ed_mouse_up(e); }
    ts_ed_cancel(e);
    e->tool = TOOL_AREA;
    float ap[][2] = {{-30, 20}, {40, 70}, {-20, 110}};
    for (int i = 0; i < 3; i++) { float sx, sy; world_to_screen(e, ap[i][0], ap[i][1], &sx, &sy); ts_ed_mouse_down(e, (int)sx, (int)sy); ts_ed_mouse_up(e); }
    e->tool = TOOL_PREFAB; e->new_prefab_yaw = 0;
    { int types[3] = {PF_HW_STRAIGHT, PF_HW_ONRAMP, PF_HW_CURVE}; float sx, sy; world_to_screen(e, 130, -10, &sx, &sy);
      for (int i = 0; i < 3; i++) {
        e->new_prefab_type = types[i];
        if (i) { vec3 xp; float xy; ts_prefab_exit(&e->map.prefabs[e->map.nprefabs - 1], &xp, &xy); world_to_screen(e, xp.x, xp.z, &sx, &sy); }
        ts_ed_mouse_down(e, (int)sx, (int)sy); ts_ed_mouse_up(e);
      } }
    e->tool = TOOL_BUILDING; { float sx, sy; world_to_screen(e, 20, 60, &sx, &sy); ts_ed_mouse_down(e, (int)sx, (int)sy); ts_ed_mouse_up(e); }
    e->tool = TOOL_SELECT;
    /* Endpunkt der ersten Strasse greifen (60,20), nach oben ziehen und Hoehe aendern */
    float sx, sy; world_to_screen(e, 60, 20, &sx, &sy);
    ts_ed_mouse_down(e, (int)sx, (int)sy);
    ts_ed_mouse_move(e, (int)sx + 20, (int)sy - 10);
    for (int i = 0; i < 12; i++) ts_ed_wheel(e, (int)sx + 20, (int)sy - 10, 1, 1);
    ts_ed_mouse_up(e);
    for (int i = 0; i < 4; i++) { e->time += 1.0; }
    printf("test: prefabs=%d buildings=%d\n", e->map.nprefabs, e->map.nbuildings);
    printf("test: roads=%d areas=%d  p1.y=%.2f  road0.p1=(%.1f,%.1f)\n", e->map.nroads, e->map.nareas,
           e->map.roads[0].p1.y, e->map.roads[0].p1.x, e->map.roads[0].p1.z);
    ts_ed_wheel(e, 0, 0, 0, 0);
    if (opt_view < 0) { e->height_view = 1; e->rs.view_mode = TS_VIEW_ZBUFFER; }
  }

  rebuild(e);
  double t_prev = platform_time(); int nframes = 0;
  ts_scene sc; memset(&sc, 0, sizeof sc);
  while (!e->plat.quit && !e->quit) {
    platform_poll(&e->plat);
    ts_platform *p = &e->plat;
    double now = platform_time(); float dt = (float)(now - t_prev); t_prev = now;
    if (dt > 0.1f) dt = 0.1f;
    e->time += dt;
    if (p->resized) { e->be->resize(e->rd, p->width, p->height); e->W = p->width; e->H = p->height; }
    int ctrl = p->down[SDL_SCANCODE_LCTRL] || p->down[SDL_SCANCODE_RCTRL];
    int shift = p->down[SDL_SCANCODE_LSHIFT] || p->down[SDL_SCANCODE_RSHIFT];
    update_keys(e, dt);
    /* Maus */
    if (p->mouse_pressed & SDL_BUTTON(SDL_BUTTON_LEFT)) ts_ed_mouse_down(e, p->mouse_x, p->mouse_y);
    else if (p->mouse_down & SDL_BUTTON(SDL_BUTTON_LEFT)) { if (p->mouse_dx || p->mouse_dy) ts_ed_mouse_move(e, p->mouse_x, p->mouse_y); }
    else { if (e->drag != DRAG_NONE) ts_ed_mouse_up(e); e->mouse_x = p->mouse_x; e->mouse_y = p->mouse_y; }
    if (p->mouse_down & (SDL_BUTTON(SDL_BUTTON_RIGHT) | SDL_BUTTON(SDL_BUTTON_MIDDLE))) {
      e->cx -= p->mouse_dx * mpp(e); e->cz -= p->mouse_dy * mpp(e);
    }
    if (p->wheel) {
      if (ctrl) {      /* Zoom auf den Mauszeiger */
        float wx0, wz0; ts_ed_screen_to_world(e, p->mouse_x, p->mouse_y, &wx0, &wz0);
        e->view_h = ts_clampf(e->view_h * powf(0.85f, (float)p->wheel), 20.0f, 6000.0f);
        float wx1, wz1; ts_ed_screen_to_world(e, p->mouse_x, p->mouse_y, &wx1, &wz1);
        e->cx += wx0 - wx1; e->cz += wz0 - wz1;
      } else ts_ed_wheel(e, p->mouse_x, p->mouse_y, p->wheel, shift);
    }
    if (e->dirty && (e->drag == DRAG_NONE || e->time - e->last_build > 0.15)) rebuild(e);

    e->rs.zbuf_height_mode = 1;
    float aspect = (float)e->W / (float)(e->H > 0 ? e->H : 1);
    float hh = e->view_h * 0.5f, hw = hh * aspect;
    sc.camera.view = m4_look_at(v3(e->cx, 600, e->cz), v3(e->cx, 0, e->cz), v3(0, 0, -1));
    sc.camera.proj = m4_ortho(-hw, hw, -hh, hh, 1.0f, 1200.0f);
    sc.camera.znear = 1.0f; sc.camera.zfar = 1200.0f;
    sc.camera.pos = v3(e->cx, 600, e->cz);
    sc.light.dir = v3_norm(v3(0.4f, 0.8f, 0.3f));
    sc.light.color = v3(3.0f, 2.8f, 2.4f);
    sc.light.ambient = v3(0.5f, 0.6f, 0.8f);
    sc.light.sky_color = v3(1.5f, 2.2f, 3.5f);
    sc.instances = e->mr.inst; sc.ninstances = e->mr.ninst;
    sc.time = (float)e->time; sc.dt = dt;
    draw_overlay(e);
    sc.ui = e->ui; sc.nui = e->nui;
    e->be->render(e->rd, &sc, &e->rs);
    nframes++;
    if (frames && nframes >= frames) break;
  }
  if (shot && e->be->screenshot) e->be->screenshot(e->rd, shot);
  if (test) { ts_map_save(&e->map, "/tmp/editor_test.map"); }
  for (int i = 0; i < e->nundo; i++) snap_free(&e->undo[i]);
  ts_map_render_free(&e->mr);
  ts_map_free(&e->map);
  e->be->destroy(e->rd);
  platform_shutdown(&e->plat);
  free(e->ui); free(e->uitext); free(e);
  return 0;
}

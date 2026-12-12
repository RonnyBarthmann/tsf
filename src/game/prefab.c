/* prefab.c - Autobahn-Prefabs: Gerade, Kurve, Auffahrt, Abfahrt.
 * Ein Prefab ist eine parametrische Gruppe von Strassen relativ zu (pos, yaw). Die Strassen werden
 * beim Laden/Aendern neu erzeugt und mit road.prefab = Index+1 markiert (nicht einzeln gespeichert).
 * Autobahn = zwei baulich getrennte Richtungsfahrbahnen (je 2 Spuren, Einbahn), Rechtsverkehr. */
#include <string.h>
#include <math.h>
#include "game/map.h"
#include "core/util.h"

#define HW_LANES 2
#define HW_WIDTH (TS_LANE_W * HW_LANES)      /* 7 m je Richtungsfahrbahn */
#define HW_OFF 6.5f                          /* Mittelabstand der Fahrbahnen von der Mittelachse */
#define RAMP_LAT 45.0f                       /* seitlicher Abstand des freien Rampenendes */
#define RAMP_WIDTH 4.5f

const char *ts_prefab_name(int type) {
  static const char *n[PF_TYPE_COUNT] = {"Autobahn gerade", "Autobahn Kurve", "Auffahrt", "Abfahrt"};
  return type >= 0 && type < PF_TYPE_COUNT ? n[type] : "?";
}

void ts_prefab_defaults(int type, float *p0, float *p1) {
  switch (type) {
    case PF_HW_STRAIGHT: *p0 = 100.0f; *p1 = 0; break;
    case PF_HW_CURVE:    *p0 = 30.0f;  *p1 = 400.0f; break;     /* Winkel in Grad (+ = links), Radius */
    default:             *p0 = 220.0f; *p1 = 0; break;          /* Laenge */
  }
}

/* Punkt in Prefab-Koordinaten: along (vorwaerts), lat (rechts) */
static vec3 pose(vec3 o, float yaw, float along, float lat) {
  return v3_add(v3_add(o, v3_scale(ts_yaw_dir(yaw), along)), v3_scale(ts_yaw_right(yaw), lat));
}

static ts_road hw_road(vec3 a, float ya, vec3 b, float yb, float tension) {
  ts_road r = ts_road_default(a, ya, b, yb);
  r.width = HW_WIDTH; r.lanes_fwd = HW_LANES; r.lanes_back = 0; r.tension = tension;
  return r;
}

static ts_road ramp_road(vec3 a, float ya, vec3 b, float yb) {
  ts_road r = ts_road_default(a, ya, b, yb);
  r.width = RAMP_WIDTH; r.lanes_fwd = 1; r.lanes_back = 0; r.tension = 1.0f;
  return r;
}

/* Mittelpunkt und Gier am Ende des Prefabs */
void ts_prefab_exit(const ts_prefab *p, vec3 *pos, float *yaw) {
  if (p->type == PF_HW_CURVE) {
    float th = p->p0 * TS_DEG2RAD, R = p->p1, s = th >= 0 ? 1.0f : -1.0f, a = fabsf(th);
    *pos = pose(p->pos, p->yaw, R * sinf(a), -s * R * (1.0f - cosf(a)));
    *yaw = p->yaw + th;
  } else {
    *pos = pose(p->pos, p->yaw, p->p0, 0);
    *yaw = p->yaw;
  }
}

int ts_prefab_ramp_end(const ts_prefab *p, vec3 *pos, float *yaw) {
  if (p->type == PF_HW_ONRAMP) { *pos = pose(p->pos, p->yaw, 0, RAMP_LAT); *yaw = p->yaw; return 1; }
  if (p->type == PF_HW_OFFRAMP) { *pos = pose(p->pos, p->yaw, p->p0, RAMP_LAT); *yaw = p->yaw; return 1; }
  return 0;
}

int ts_prefab_generate(const ts_prefab *p, ts_road *out, int max) {
  int n = 0;
  vec3 o = p->pos; float y = p->yaw;
  if (max < 6) return 0;
  switch (p->type) {
    case PF_HW_STRAIGHT: {
      float L = p->p0 < 5 ? 5 : p->p0;
      out[n++] = hw_road(pose(o, y, 0, HW_OFF), y, pose(o, y, L, HW_OFF), y, 1.0f);
      out[n++] = hw_road(pose(o, y, L, -HW_OFF), y + TS_PI, pose(o, y, 0, -HW_OFF), y + TS_PI, 1.0f);
      break; }
    case PF_HW_CURVE: {
      float th = p->p0 * TS_DEG2RAD;
      if (fabsf(th) < 0.01f) th = th < 0 ? -0.01f : 0.01f;
      float R = p->p1 < 60 ? 60 : p->p1;
      vec3 e; float ye; ts_prefab fixed = *p; fixed.p1 = R; ts_prefab_exit(&fixed, &e, &ye);
      float a = fabsf(th) * 0.5f;
      float tension = 2.0f * tanf(fabsf(th) * 0.25f) / sinf(a);
      out[n++] = hw_road(pose(o, y, 0, HW_OFF), y, pose(e, ye, 0, HW_OFF), ye, tension);
      out[n++] = hw_road(pose(e, ye, 0, -HW_OFF), ye + TS_PI, pose(o, y, 0, -HW_OFF), y + TS_PI, tension);
      break; }
    case PF_HW_ONRAMP: {
      float L = p->p0 < 120 ? 120 : p->p0, M = L - 50.0f;           /* M = Einfaedelpunkt */
      out[n++] = hw_road(pose(o, y, 0, HW_OFF), y, pose(o, y, M, HW_OFF), y, 1.0f);
      out[n++] = hw_road(pose(o, y, M, HW_OFF), y, pose(o, y, L, HW_OFF), y, 1.0f);
      out[n++] = hw_road(pose(o, y, L, -HW_OFF), y + TS_PI, pose(o, y, 0, -HW_OFF), y + TS_PI, 1.0f);
      out[n++] = ramp_road(pose(o, y, 0, RAMP_LAT), y, pose(o, y, M, HW_OFF), y);
      break; }
    case PF_HW_OFFRAMP: {
      float L = p->p0 < 120 ? 120 : p->p0, D = 50.0f;               /* D = Ausfaedelpunkt */
      out[n++] = hw_road(pose(o, y, 0, HW_OFF), y, pose(o, y, D, HW_OFF), y, 1.0f);
      out[n++] = hw_road(pose(o, y, D, HW_OFF), y, pose(o, y, L, HW_OFF), y, 1.0f);
      out[n++] = hw_road(pose(o, y, L, -HW_OFF), y + TS_PI, pose(o, y, 0, -HW_OFF), y + TS_PI, 1.0f);
      out[n++] = ramp_road(pose(o, y, D, HW_OFF), y, pose(o, y, L, RAMP_LAT), y);
      break; }
    default: break;
  }
  return n;
}

void ts_map_regen_prefabs(ts_map *m) {
  int w = 0;
  for (int i = 0; i < m->nroads; i++) if (!m->roads[i].prefab) m->roads[w++] = m->roads[i];
  m->nroads = w;
  for (int i = 0; i < m->nprefabs; i++) {
    ts_road rs[8];
    int n = ts_prefab_generate(&m->prefabs[i], rs, 8);
    for (int k = 0; k < n; k++) { rs[k].prefab = i + 1; ts_map_add_road(m, rs[k]); }
  }
  m->cache_valid = 0;
}

int ts_map_add_prefab(ts_map *m, ts_prefab p) {
  TS_ARR_PUSH(m->prefabs, m->nprefabs, m->capprefabs, p);
  ts_map_regen_prefabs(m);
  return m->nprefabs - 1;
}

void ts_map_remove_prefab(ts_map *m, int i) {
  if (i < 0 || i >= m->nprefabs) return;
  memmove(&m->prefabs[i], &m->prefabs[i + 1], (size_t)(m->nprefabs - i - 1) * sizeof(ts_prefab));
  m->nprefabs--;
  ts_map_regen_prefabs(m);
}

/* particles.h - einfaches Partikelsystem (Reifenqualm, Staub, Auspuff) als Billboard-Instanzen */
#ifndef TS_PARTICLES_H
#define TS_PARTICLES_H
#include "physics/vehicle.h"
#include "render/render.h"

#define TS_MAX_PARTICLES 768

typedef struct {
  vec3 p, v, col;
  float age, life, size0, size1, a0, drag, buoy;
  int active;
} ts_particle;

typedef struct {
  ts_particle p[TS_MAX_PARTICLES];
  int next;                 /* Ringpuffer-Schreibposition */
  uint32_t rng;
  float acc[TS_MAX_WHEELS + 2];
  int count;                /* aktive Partikel (Telemetrie) */
} ts_particles;

void ts_particles_init(ts_particles *ps);
void ts_particles_clear(ts_particles *ps);
void ts_particles_emit(ts_particles *ps, vec3 pos, vec3 vel, vec3 col, float life, float size0, float size1, float alpha, float drag, float buoy);
/* Emission aus dem Fahrzeugzustand (Reifenqualm bei Schlupf, Staub abseits der Strasse, Auspuff) + Simulation */
void ts_particles_update(ts_particles *ps, const ts_vehicle *v, float dt);
/* Schreibt sortierte (hinten -> vorn) Blend-Instanzen; billboard-Achsen aus der Kamera */
int ts_particles_build(const ts_particles *ps, vec3 cam_pos, vec3 cam_right, vec3 cam_up,
                       ts_mesh_id quad, ts_tex_id puff, ts_instance *out, int max);

#endif

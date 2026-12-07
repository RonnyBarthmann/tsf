/* meshgen.h - prozedurale Meshes/Texturen (keine Assets noetig) */
#ifndef TS_MESHGEN_H
#define TS_MESHGEN_H
#include "render/render.h"

typedef struct {
  ts_vertex *v; uint32_t nv, capv;
  uint32_t *i;  uint32_t ni, capi;
} ts_meshbuf;

void mb_init(ts_meshbuf *b);
void mb_free(ts_meshbuf *b);
void mb_clear(ts_meshbuf *b);
uint32_t mb_vertex(ts_meshbuf *b, vec3 pos, vec3 normal, vec2 uv, vec3 col);
void mb_tri(ts_meshbuf *b, uint32_t a, uint32_t b_, uint32_t c);
/* Quad a,b,c,d gegen den Uhrzeigersinn von der Normalenseite aus gesehen */
void mb_quad(ts_meshbuf *b, uint32_t a, uint32_t b_, uint32_t c, uint32_t d);

/* Quader (achsenparallel, lokal), uv_scale = Texturwiederholungen pro Meter */
void mb_box(ts_meshbuf *b, vec3 center, vec3 half, vec3 col, float uv_scale);
/* Gitter in der XZ-Ebene bei Hoehe y; Normale +Y */
void mb_grid(ts_meshbuf *b, float x0, float z0, float sx, float sz, float y, int nx, int nz, float uv_scale, vec3 col);
/* Zylinder mit Achse entlang X (z.B. Rad), Mittelpunkt center */
void mb_cylinder_x(ts_meshbuf *b, vec3 center, float radius, float length, int segs, vec3 col);

ts_mesh_id mb_upload(const ts_meshbuf *b, const ts_backend *be, ts_renderer *r);

/* Schachbrett-Textur (linear float rgb), vom Aufrufer mit free() freizugeben */
float *tex_make_checker(int size, int cells, vec3 a, vec3 b);
/* Asphalt-aehnliches Rauschen */
float *tex_make_noise(int size, vec3 base, float amount, uint32_t seed);

#endif

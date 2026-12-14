#include <string.h>
#include "render/render.h"

const ts_backend *ts_render_find_backend(const char *name) {
  if (!name || !strcmp(name, "software")) return &ts_backend_software;
  if (!strcmp(name, "software_fast")) return &ts_backend_software_fast;
#ifdef TS_HAVE_OPENGL
  if (!strcmp(name, "opengl")) return &ts_backend_opengl;
#endif
#ifdef TS_HAVE_VULKAN
  if (!strcmp(name, "vulkan")) return &ts_backend_vulkan;
#endif
  return NULL;
}

ts_render_settings ts_render_default_settings(void) {
  ts_render_settings s;
  memset(&s, 0, sizeof s);
  s.view_mode = TS_VIEW_TEXTURED;
  s.color_bits = 8;
  s.dither = 1;
  s.auto_exposure = 1;
  s.exposure = 1.0f;
  s.exposure_speed = 1.5f;
  s.exposure_target = 0.45f;
  s.tonemap = 2;
  s.zbuf_near_far[0] = 0.5f;
  s.zbuf_near_far[1] = 200.0f;
  s.zbuf_height_mode = 0;
  s.zbuf_min_h = -5.0f;
  s.zbuf_max_h = 50.0f;
  return s;
}

/* Position + (optional) Ausrichtung entlang des Pfades. */
mat4 ts_path_eval(const ts_path_anim *p, float time) {
  float d = p->offset + p->speed * time;
  float len = p->length > 1e-4f ? p->length : 1e-4f;
  float u;
  if (p->loop) { d = fmodf(d, len); if (d < 0) d += len; u = d / len; }
  else u = ts_clampf(d / len, 0.0f, 1.0f);
  vec3 pos = hermite_eval(&p->curve, u);
  mat4 m = m4_identity();
  if (p->align_to_path) {
    vec3 f = v3_norm(hermite_tangent(&p->curve, u));
    float yaw = atan2f(f.x, f.z);
    float pitch = -asinf(ts_clampf(f.y, -1.0f, 1.0f));
    m = m4_mul(m4_rot_y(yaw), m4_rot_x(pitch));
  }
  M4(m, 0, 3) = pos.x; M4(m, 1, 3) = pos.y; M4(m, 2, 3) = pos.z;
  return m;
}

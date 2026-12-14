/* render.h - Renderer-Schnittstelle (identisch fuer Software/OpenGL/Vulkan)
 *
 * Pipeline (Software-Renderer als Referenz, GL/VK bilden sie nach):
 *   Mesh-Tabelle -> Szene/Animation (Pfade) -> Vertex-Shader -> Clipping
 *   -> Viewport-Transformation -> Backface-Culling -> Rasterizer (Pixel-Shader)
 *   -> Post-Processing (Auto-Exposure, Tone-Mapping, Dithering)
 *
 * Alle Farben/Helligkeiten sind lineare float-Werte (HDR, nicht auf 0..1 begrenzt).
 * Erst im allerletzten Schritt wird mit der Exposure multipliziert, tonemapped
 * und mit Dithering auf die Ausgabe-Bittiefe reduziert.
 */
#ifndef TS_RENDER_H
#define TS_RENDER_H

#include <stdint.h>
#include "core/tsmath.h"

/* ---------- Daten ---------- */

typedef struct {
  vec3 pos;
  vec3 normal;
  vec2 uv;
  vec3 color;   /* Vertexfarbe (linear, multipliziert mit Textur) */
} ts_vertex;

typedef int ts_mesh_id;
typedef int ts_tex_id;
#define TS_INVALID (-1)

/* Textur: lineare float-RGB-Texel (HDR-faehig). */
typedef struct {
  int w, h;
  const float *rgb;   /* w*h*3 floats, wird beim Upload kopiert */
} ts_texture_desc;

typedef struct {
  const ts_vertex *verts;
  uint32_t nverts;
  const uint32_t *indices;  /* Dreiecksliste, 3 pro Dreieck */
  uint32_t nindices;
} ts_mesh_desc;

/* Pfad-Animation: Objekt folgt einem Hermite-Pfad, einmal definiert.
 * Position = Spline(t), Ausrichtung folgt Tangente (optional). */
typedef struct {
  hermite3 curve;
  float length;        /* Bogenlaenge in m */
  float speed;         /* m/s */
  float offset;        /* Startversatz in m */
  int loop;            /* 1 = Wiederholung, 0 = am Ende stehenbleiben */
  int align_to_path;   /* Objekt-Z folgt der Tangente */
} ts_path_anim;

enum {
  TS_INST_VISIBLE   = 1 << 0,
  TS_INST_UNLIT     = 1 << 1,   /* Eigenleuchten: keine Beleuchtung */
  TS_INST_DOUBLE_SIDED = 1 << 2, /* kein Backface-Culling */
  TS_INST_BLEND     = 1 << 3,   /* alpha-blending (Partikel): Deckkraft = alpha * Textur.r, kein Z-Schreiben, nach allen opaken Objekten (Reihenfolge = Zeichenreihenfolge) */
  TS_INST_NO_SHADOW = 1 << 4    /* wirft keinen Schatten (flache Bodenflaechen, Partikel) */
};

typedef struct {
  ts_mesh_id mesh;
  ts_tex_id texture;           /* TS_INVALID = weiss */
  mat4 transform;              /* Modell->Welt (wird bei Pfad ueberschrieben/ergaenzt) */
  vec3 tint;                   /* Multiplikator, (1,1,1) = neutral */
  uint32_t flags;
  const ts_path_anim *path;    /* NULL = statisch */
  float time_offset;
  float alpha;                 /* nur mit TS_INST_BLEND: Deckkraft 0..1 */
} ts_instance;

typedef struct {
  vec3 dir;          /* Richtung ZUR Lichtquelle (normalisiert) */
  vec3 color;        /* HDR Strahlungsstaerke, z.B. (3,2.8,2.4) fuer Sonne */
  vec3 ambient;      /* ambiente Helligkeit */
  vec3 sky_color;    /* Hintergrund/Himmel (HDR) */
} ts_light;

typedef struct {
  mat4 view;
  mat4 proj;
  vec3 pos;
  float znear, zfar;
} ts_camera;

typedef enum {
  TS_VIEW_TEXTURED = 0,
  TS_VIEW_ZBUFFER,
  TS_VIEW_WIREFRAME,
  TS_VIEW_NORMALS_VIEW,
  TS_VIEW_NORMALS_WORLD,
  TS_VIEW_COUNT
} ts_view_mode;

typedef struct {
  ts_view_mode view_mode;
  int color_bits;          /* simulierte Ausgabe-Bittiefe pro Kanal: 1..8 */
  int dither;              /* 0 = aus (Quantisierung), 1 = Fehlerdiffusion */
  int auto_exposure;       /* 1 = automatisch (Eye Adaptation) */
  float exposure;          /* manueller Faktor (oder Startwert bei auto) */
  float exposure_speed;    /* Anpassungsgeschwindigkeit */
  float exposure_target;   /* Ziel-Mittelhelligkeit (nach Tonemap) */
  int shadows;             /* 0 = aus, 1 = Schattenkarte */
  int threads;             /* Software-Renderer: Threads (0 = automatisch = CPU-Kerne) */
  int tonemap;             /* 0 = clamp, 1 = Reinhard, 2 = ACES-Naeherung */
  float zbuf_near_far[2];  /* Z-Buffer-Ansicht: Bereich (bei ortho: Hoehen min/max) */
  int zbuf_height_mode;    /* 1 = Helligkeit ~ Welt-Hoehe (Editor), 0 = ~ Tiefe */
  float zbuf_min_h, zbuf_max_h;
} ts_render_settings;

/* 2D-Overlay (HUD/Menue): wird nach dem Post-Processing in Pixelkoordinaten gezeichnet */
typedef enum { TS_UI_RECT = 0, TS_UI_TEXT } ts_ui_type;
typedef struct {
  ts_ui_type type;
  float x, y, w, h;        /* Pixel (Text: x,y = linke obere Ecke, w,h ignoriert) */
  float r, g, b, a;        /* Farbe 0..1 (Display-Raum), a = Deckkraft */
  const char *text;        /* nur TS_UI_TEXT, '\n' erlaubt */
  int scale;               /* Textvergroesserung (>=1) */
} ts_ui_cmd;

typedef struct {
  const ts_instance *instances;
  int ninstances;
  const ts_ui_cmd *ui;
  int nui;
  ts_light light;
  ts_camera camera;
  vec3 fog_color;    /* Nebelfarbe (HDR) */
  float fog_density; /* exp(-d*density); 0 = kein Nebel */
  vec3 shadow_center; float shadow_radius;  /* Schattenkarte deckt diese Kugel um shadow_center ab (nur mit settings.shadows) */
  float time;     /* Szenenzeit in s fuer Pfad-Animation */
  float dt;       /* Delta fuer Eye Adaptation */
} ts_scene;

/* ---------- Backend-Schnittstelle ---------- */

typedef struct ts_renderer ts_renderer;

typedef struct {
  const char *name;
  uint32_t sdl_window_flags;  /* z.B. SDL_WINDOW_OPENGL; 0 fuer Software */

  ts_renderer *(*create)(void *sdl_window, int width, int height);
  void (*destroy)(ts_renderer *r);
  void (*resize)(ts_renderer *r, int width, int height);

  ts_mesh_id (*mesh_create)(ts_renderer *r, const ts_mesh_desc *d);
  void (*mesh_destroy)(ts_renderer *r, ts_mesh_id id);
  ts_tex_id (*texture_create)(ts_renderer *r, const ts_texture_desc *d);
  void (*texture_destroy)(ts_renderer *r, ts_tex_id id);

  /* Rendert einen kompletten Frame und gibt ihn aus (present inklusive). */
  void (*render)(ts_renderer *r, const ts_scene *scene, const ts_render_settings *s);

  /* Statistik fuer Debug-Anzeige (Dreiecke gezeichnet, etc.). */
  void (*stats)(ts_renderer *r, int *tris_in, int *tris_drawn, float *cur_exposure);

  /* Letzten Frame als PPM (P6) speichern (Tests/Screenshots). 1 = ok. */
  int (*screenshot)(ts_renderer *r, const char *path);
} ts_backend;

extern const ts_backend ts_backend_software;
extern const ts_backend ts_backend_software_fast;   /* optimierter Software-Renderer (swfast_renderer.c) */
#ifdef TS_HAVE_OPENGL
extern const ts_backend ts_backend_opengl;
#endif
#ifdef TS_HAVE_VULKAN
extern const ts_backend ts_backend_vulkan;
#endif

/* Backend per Name waehlen ("software", "opengl", "vulkan"); NULL falls nicht verfuegbar. */
const ts_backend *ts_render_find_backend(const char *name);
ts_render_settings ts_render_default_settings(void);

/* Pfad auswerten (gemeinsam fuer alle Backends, damit Animation identisch ist) */
mat4 ts_path_eval(const ts_path_anim *p, float time);

#endif

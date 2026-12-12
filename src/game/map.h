/* map.h - Kartendaten: Strassen (Hermite), Flaechen (Dreiecke), Baeume, Tracks */
#ifndef TS_MAP_H
#define TS_MAP_H
#include <stdio.h>
#include "core/tsmath.h"
#include "render/render.h"

#define TS_LANE_W 3.5f
#define TS_SHOULDER_W 1.2f

typedef enum { SURF_ASPHALT = 0, SURF_GRAVEL, SURF_DIRT, SURF_GRASS, SURF_COUNT } ts_surface;
typedef enum { ROAD_ASPHALT = 0, ROAD_GRAVEL, ROAD_DIRT, ROAD_TYPE_COUNT } ts_road_type;
typedef enum { AREA_GRASS = 0, AREA_FOREST, AREA_DIRT, AREA_GRAVEL, AREA_TYPE_COUNT } ts_area_type;
typedef enum { TREE_PINE = 0, TREE_ROUND, TREE_TYPE_COUNT } ts_tree_type;

/* Strassensegment: zwei Endpunkte (Position + Yaw in Fahrtrichtung), Pfad = Hermite-Spline */
typedef struct {
  vec3 p0; float yaw0;
  vec3 p1; float yaw1;
  int type;                 /* ts_road_type */
  float width;              /* Gesamtbreite der Fahrbahn in m */
  int lanes_fwd, lanes_back;/* Spuren in/gegen Segmentrichtung */
  float tension;            /* Tangentenfaktor, Standard 1.0 */
  int prefab;               /* 0 = frei, sonst Prefab-Index+1 (wird aus dem Prefab erzeugt, nicht einzeln gespeichert) */
} ts_road;

/* Flaeche: Dreieck */
typedef struct {
  vec3 p[3];
  int type;                 /* ts_area_type */
  float tree_density;       /* Baeume pro 100 m^2 (nur Wald) */
} ts_area;

/* Einzelner, explizit platzierter Baum */
typedef struct { vec3 pos; float yaw; int type; float scale; } ts_tree;

/* Haus: Grundflaeche w (x) mal d (z), Wandhoehe h, Dachhoehe roof, gedreht um yaw */
typedef struct { vec3 pos; float yaw; float w, d, h, roof; int type; } ts_building;

/* Prefab (z.B. Autobahn-Segment); erzeugt Strassen relativ zu pos/yaw. p0/p1: typabhaengige Parameter */
typedef enum { PF_HW_STRAIGHT = 0, PF_HW_CURVE, PF_HW_ONRAMP, PF_HW_OFFRAMP, PF_TYPE_COUNT } ts_prefab_type;
typedef struct { int type; vec3 pos; float yaw; float p0, p1; } ts_prefab;

/* Cache fuer schnelle Bodenabfragen (wird von map_update_cache gebaut) */
typedef struct {
  vec3 *pts; int n;
  float half, shoulder;
  float minx, maxx, minz, maxz;
  int type;
} ts_road_cache;

typedef struct {
  char name[64];
  ts_road *roads; int nroads, caproads;
  ts_area *areas; int nareas, capareas;
  ts_tree *trees; int ntrees, captrees;
  ts_building *buildings; int nbuildings, capbuildings;
  ts_prefab *prefabs; int nprefabs, capprefabs;
  vec3 spawn_pos; float spawn_yaw;
  ts_road_cache *rc;   /* nroads Eintraege */
  int cache_valid;
} ts_map;

typedef struct {
  float y;
  vec3 normal;
  ts_surface surface;
  int on_road;
  int road_index;
} ts_ground;

void ts_map_init(ts_map *m);
void ts_map_free(ts_map *m);
int  ts_map_add_road(ts_map *m, ts_road r);     /* gibt Index zurueck */
int  ts_map_add_area(ts_map *m, ts_area a);
int  ts_map_add_tree(ts_map *m, ts_tree t);
void ts_map_remove_road(ts_map *m, int i);
void ts_map_remove_area(ts_map *m, int i);
void ts_map_remove_tree(ts_map *m, int i);
int  ts_map_add_building(ts_map *m, ts_building b);
void ts_map_remove_building(ts_map *m, int i);

/* Prefabs (prefab.c) */
int  ts_map_add_prefab(ts_map *m, ts_prefab p);      /* erzeugt auch die Strassen */
void ts_map_remove_prefab(ts_map *m, int i);
void ts_map_regen_prefabs(ts_map *m);                 /* alle prefab-Strassen neu erzeugen (Strassenindizes aendern sich!) */
int  ts_prefab_generate(const ts_prefab *p, ts_road *out, int max);  /* Anzahl erzeugter Strassen */
const char *ts_prefab_name(int type);
void ts_prefab_defaults(int type, float *p0, float *p1);
void ts_prefab_exit(const ts_prefab *p, vec3 *pos, float *yaw);          /* Ausgangspose (Mitte) */
/* freie Rampenenden (Anschlusspunkte fuer Zufahrtsstrassen); Rueckgabe 1 wenn vorhanden */
int  ts_prefab_ramp_end(const ts_prefab *p, vec3 *pos, float *yaw);
/* Welt-Generator: mehrere Staedte, Autobahnring, Wald (generator.c) */
void ts_map_make_world(ts_map *m);


/* Teilt Strasse i bei Kurvenparameter t (0..1) in zwei Segmente; Rueckgabe: Index des zweiten Segments, -1 bei Fehler */
int ts_map_split_road(ts_map *m, int i, float t);

ts_road ts_road_default(vec3 p0, float yaw0, vec3 p1, float yaw1);
hermite3 ts_road_curve(const ts_road *r);

int  ts_map_save(const ts_map *m, const char *path);
int  ts_map_load(ts_map *m, const char *path);
void ts_map_make_demo(ts_map *m);

/* Bodenabfrage (Hoehenfeld): immer gueltig; Rueckgabe 1 = Objekt getroffen, 0 = Basisboden */
void ts_map_update_cache(ts_map *m);
int  ts_map_query(ts_map *m, float x, float z, ts_ground *g);
float ts_surface_grip(ts_surface s);          /* Reibungsfaktor (Asphalt = 1) */
float ts_surface_rolling_resistance(ts_surface s);

/* Tracks (Spuren fuer NPCs): lane 0..lanes_fwd-1 in Segmentrichtung (0 = mittennah),
 * lane lanes_fwd..lanes_fwd+lanes_back-1 gegen Segmentrichtung. */
int  ts_road_lane_count(const ts_road *r);
int  ts_road_lane_reverse(const ts_road *r, int lane);
void ts_map_track_path(const ts_map *m, int road, int lane, ts_path_anim *out);
/* Naechstes Segment in Fahrtrichtung (Endpunkt-Matching). 1 = gefunden. */
int  ts_map_next_tracks(const ts_map *m, int road, int lane, int *out_road, int *out_lane, int max);   /* alle Folgespuren */
int  ts_map_next_track(const ts_map *m, int road, int lane, int *out_road, int *out_lane);

/* ---------- Render-Aufbau (map_mesh.c) ---------- */
typedef struct {
  const ts_backend *be; ts_renderer *rd;
  ts_instance *inst; int ninst, capinst;
  ts_mesh_id *meshes; int nmeshes, capmeshes;
  ts_tex_id tex[16];
} ts_map_render;

/* Baut alle statischen Meshes (Chunks) + Instanzen. Kann mehrfach aufgerufen werden
 * (loescht vorher). Z-Buffer-Ansicht nutzt die gleichen Meshes. */
void ts_map_render_build(ts_map_render *mr, ts_map *m, const ts_backend *be, ts_renderer *rd);
void ts_map_render_free(ts_map_render *mr);

#endif

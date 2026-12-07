/* npc.h - NPC-Fahrzeuge: starr auf Schienen (Spline-Tracks), bei Kollision einfache Physik */
#ifndef TS_NPC_H
#define TS_NPC_H
#include "physics/body.h"
#include "physics/vehicle.h"
#include "physics/collide.h"
#include "game/map.h"

typedef struct {
  int active;
  int physical;            /* 0 = Schiene, 1 = Physik */
  vec3 size;               /* Breite, Hoehe, Laenge */
  float mass;
  vec3 color;
  /* Schiene */
  int road, lane;
  ts_path_anim path;       /* curve + length; speed = Sollgeschwindigkeit */
  float s;                 /* zurueckgelegte Strecke auf dem aktuellen Track */
  float speed;
  /* Physik */
  ts_body body;
  float brake_timer;       /* nach Kollision: Zeit seit Aktivierung */
  float yaw_rail;
  vec3 pos_rail;           /* aktuelle Position auf der Schiene (fuer Darstellung vor Aktivierung) */
  mat4 matrix;             /* Darstellung */
} ts_npc;

typedef struct {
  ts_npc *npcs; int n, cap;
} ts_npc_world;

void ts_npc_world_init(ts_npc_world *w);
void ts_npc_world_free(ts_npc_world *w);
/* NPC auf Track (road, lane) bei Strecke s0 spawnen. Gibt Index oder -1 */
int ts_npc_spawn(ts_npc_world *w, const ts_map *m, int road, int lane, float s0, float speed, vec3 size, float mass, vec3 color);
/* ein Substep: Schienen vorruecken, Physik, Kollision mit Spielerfahrzeug (nullable) */
void ts_npc_world_step(ts_npc_world *w, ts_map *m, ts_vehicle *player, float dt);
/* Hilfsfunktion fuer den Spieler-Callback */
void ts_npc_player_callback(void *user, float dt);
typedef struct { ts_npc_world *w; ts_map *m; ts_vehicle *v; } ts_npc_cb_data;

#endif

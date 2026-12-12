/* autopilot.h - einfacher Autopilot: folgt Fahrspuren, wählt an Abzweigen nur Wege ohne Sackgasse,
 * fährt auf Geraden schnell, bremst vor Kurven und fährt in Kurven langsamer. */
#ifndef TS_AUTOPILOT_H
#define TS_AUTOPILOT_H
#include "physics/vehicle.h"
#include "game/map.h"

#define AP_MAX_PLAN 10
#define AP_MAX_SUCC 8

typedef struct {
  /* Strassengraph (Knoten = Spur einer Strasse) */
  int nroads, nnodes;
  int *base;                 /* erster Knotenindex je Strasse */
  unsigned char *alive;      /* 1 = von hier aus endlos weiterfahrbar (keine Sackgasse) */
  int *succ, *nsucc;         /* Nachfolger (AP_MAX_SUCC je Knoten) */
  int built;
  /* geplante Route: plan[0] = aktuelle Spur */
  int plan_road[AP_MAX_PLAN], plan_lane[AP_MAX_PLAN], nplan;
  float t0;                  /* Kurvenparameter auf plan[0] */
  int has_route;
  float lost_time;
  uint32_t rng;
  /* Regler-Zustand/Telemetrie */
  float throttle, brake, steer;
  float speed_factor;        /* Tempo-Praeferenz (1 = Standard) */
  float v_target, lat_err, dist_end;
  const char *status;
} ts_autopilot;

void ts_ap_init(ts_autopilot *ap);
void ts_ap_free(ts_autopilot *ap);
/* beim Einschalten aufrufen: baut den Graphen neu und sucht die Spur unter dem Fahrzeug */
void ts_ap_engage(ts_autopilot *ap, const ts_map *m, const ts_vehicle *v);
/* pedals=0: nur Lenkung (in->steer) wird gesetzt, Gas/Bremse/Gang bleiben 0 */
/* liefert Lenk-/Gas-/Bremswerte; in->steer in [-1,1] (+ = rechts) */
void ts_ap_update(ts_autopilot *ap, const ts_map *m, const ts_vehicle *v, float dt, ts_vehicle_input *in, int pedals);

#endif

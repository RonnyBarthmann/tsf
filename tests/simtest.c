/* simtest.c - headless Fahrphysik-Test (kein SDL) */
#include "game/autopilot.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "physics/vehicle.h"
#include "physics/npc.h"

static void report(const ts_vehicle *v, float t) {
  const ts_body *b = &v->body[0];
  vec3 f = ts_body_forward(b);
  printf("t=%5.1f v=%6.1f km/h gear=%2d rpm=%5.0f lock=%d pos=(%7.1f,%5.2f,%7.1f) yaw=%6.1f° pitch=%5.1f roll=%5.1f |", t,
         v->speed * 3.6f, v->gear, v->rpm, v->locked, b->pos.x, b->pos.y, b->pos.z,
         atan2f(f.x, f.z) / TS_DEG2RAD, asinf(f.y) / TS_DEG2RAD, asinf(ts_body_right(b).y) / TS_DEG2RAD);
  if (v->has_trailer) {
    vec3 tf = ts_body_forward(&v->body[1]);
    printf(" trailer yaw=%6.1f°", atan2f(tf.x, tf.z) / TS_DEG2RAD);
  }
  printf("\n");
}

int main(int argc, char **argv) {
  ts_map map; ts_map_init(&map);
  const int apmode = argc > 1 && !strcmp(argv[1], "autopilot");
  const int world = apmode || (argc > 1 && !strcmp(argv[1], "world"));
  if (world) ts_map_make_world(&map); else ts_map_make_demo(&map);
  ts_truck_config cfg; ts_truck_config_default(&cfg);
  const char *test = argc > 1 ? argv[1] : "all";
  if (argc > 2 && !strcmp(argv[2], "empty")) cfg.payload_mass = 0;
  if (argc > 2 && !strcmp(argv[2], "notrailer")) cfg.has_trailer = 0;

  ts_vehicle v;
  if (world) ts_vehicle_init(&v, &cfg, &map, map.spawn_pos.x, map.spawn_pos.z, map.spawn_yaw);
  else ts_vehicle_init(&v, &cfg, &map, 0.0f, -30.0f, 0.0f);
  ts_vehicle_input in; memset(&in, 0, sizeof in);
  float dt = 1.0f / 60.0f, t = 0;

  /* Phase 0: setzen + ruhen */
  for (int i = 0; i < 120; i++, t += dt) ts_vehicle_update(&v, &in, &map, dt);
  printf("-- Ruhe: y=%.3f (Boden %.3f)  Federn:", v.body[0].pos.y, 0.02f);
  for (int i = 0; i < v.nwheels; i++) printf(" %.2f", v.wheels[i].compress);
  printf("\n");
  printf("   Radlasten (kN):");
  for (int i = 0; i < v.nwheels; i++) printf(" %.1f", v.wheels[i].Fz / 1000);
  printf("\n");
  report(&v, t);

  if (!strcmp(test, "accel") || !strcmp(test, "all")) {
    printf("-- Beschleunigen (D, Vollgas)\n");
    in.shift_up = 2; /* N->D braucht 1 Impuls */
    in.shift_up = 1; ts_vehicle_update(&v, &in, &map, dt); in.shift_up = 0;
    in.throttle = 1;
    for (int i = 0; i < 60 * 40; i++, t += dt) {
      ts_vehicle_update(&v, &in, &map, dt);
      if (i % 120 == 0) report(&v, t);
    }
    printf("-- Bremsen\n");
    in.throttle = 0; in.brake = 1;
    for (int i = 0; i < 60 * 12; i++, t += dt) {
      ts_vehicle_update(&v, &in, &map, dt);
      if (i % 60 == 0) report(&v, t);
      if (v.speed < 0.1f) break;
    }
  }
  if (!strcmp(test, "steer")) {
    in.shift_up = 1; ts_vehicle_update(&v, &in, &map, dt); in.shift_up = 0;
    in.throttle = 0.5f;
    for (int i = 0; i < 60 * 15; i++, t += dt) { ts_vehicle_update(&v, &in, &map, dt); }
    report(&v, t);
    printf("-- Lenken rechts\n");
    in.steer = 0.4f; in.throttle = 0.3f;
    for (int i = 0; i < 60 * 8; i++, t += dt) { ts_vehicle_update(&v, &in, &map, dt); if (i % 60 == 0) report(&v, t); }
  }
  if (apmode) {
    ts_autopilot ap; ts_ap_init(&ap); ts_ap_engage(&ap, &map, &v);
    float secs = argc > 2 ? (float)atof(argv[2]) : 300.0f;
    float dist = 0, vmaxs = 0; vec3 last = v.body[0].pos; int stuck = 0;
    printf("-- Autopilot (%.0f s)\n", secs);
    for (int i = 0; i < (int)(60 * secs); i++, t += dt) {
      ts_ap_update(&ap, &map, &v, dt, &in, 1);
      ts_vehicle_update(&v, &in, &map, dt);
      vec3 p = v.body[0].pos; dist += hypotf(p.x - last.x, p.z - last.z); last = p;
      if (v.speed > vmaxs) vmaxs = v.speed;
      if (fabsf(v.speed) < 0.3f && t > 20) stuck++; else stuck = 0;
      if (i % 300 == 0) printf("t=%5.0f pos=(%7.1f,%7.1f) v=%5.1f vt=%5.1f err=%4.1f road=%d %s\n", t, p.x, p.z, v.speed * 3.6f, ap.v_target * 3.6f, ap.lat_err, ap.plan_road[0], ap.status);
    }
    printf("Strecke %.0f m, vmax %.0f km/h, stehend-ticks %d\n", dist, vmaxs * 3.6f, stuck);
    return 0;
  }
  if (world && !apmode) {
    ts_npc_world nw; ts_npc_world_init(&nw);
    ts_npc_cb_data cb = {&nw, &map, &v};
    v.collide_cb = ts_npc_player_callback; v.collide_user = &cb;
    in.shift_up = 1; ts_vehicle_update(&v, &in, &map, dt); in.shift_up = 0;
    in.throttle = 1;
    printf("-- Weltkarte: geradeaus, dann nach rechts in ein Haus\n");
    for (int i = 0; i < 60 * 40; i++, t += dt) {
      if (i > 60 * 12) { in.steer = -0.35f; in.throttle = 0.6f; }
      ts_vehicle_update(&v, &in, &map, dt);
      if (i % 120 == 0) report(&v, t);
    }
    ts_npc_world_free(&nw);
  }
  if (!strcmp(test, "npc")) {
    ts_npc_world nw; ts_npc_world_init(&nw);
    ts_npc_cb_data cb = {&nw, &map, &v};
    v.collide_cb = ts_npc_player_callback; v.collide_user = &cb;
    /* NPC auf Strasse 0, Spur 0 (in Fahrtrichtung), 55 m vor dem Spawn (Strasse beginnt bei z=-40) */
    int id = ts_npc_spawn(&nw, &map, 0, 0, 60.0f, 3.0f, v3(1.9f, 1.5f, 4.5f), 1500, v3(0.8f, 0.1f, 0.1f));
    in.shift_up = 1; ts_vehicle_update(&v, &in, &map, dt); in.shift_up = 0;
    in.throttle = 1;
    for (int i = 0; i < 60 * 30; i++, t += dt) {
      ts_vehicle_update(&v, &in, &map, dt);
      if (i % 60 == 0) {
        ts_npc *n = &nw.npcs[id];
        vec3 p = n->physical ? n->body.pos : n->pos_rail;
        printf("t=%4.1f truck z=%6.1f v=%5.1f km/h | npc %s z=%6.1f x=%5.1f v=%5.1f km/h\n", t, v.body[0].pos.z, v.speed * 3.6f,
               n->physical ? "PHYS" : "rail", p.z, p.x, (n->physical ? n->body.vel.z : n->speed) * 3.6f);
      }
    }
    ts_npc_world_free(&nw);
  }
  ts_map_free(&map);
  return 0;
}

/* game.h - Spiel: Zustand, Einstellungen, Tastenbelegung, Menue */
#ifndef TS_GAME_H
#define TS_GAME_H
#include "platform/platform.h"
#include "render/render.h"
#include "render/meshgen.h"
#include "physics/vehicle.h"
#include "physics/npc.h"
#include "game/map.h"
#include "game/autopilot.h"
#include "game/particles.h"

/* ---------- Aktionen / Tastenbelegung ---------- */
typedef enum {
  ACT_THROTTLE, ACT_BRAKE, ACT_STEER_LEFT, ACT_STEER_RIGHT, ACT_HANDBRAKE, ACT_DIFFLOCK,
  ACT_SHIFT_UP, ACT_SHIFT_DOWN, ACT_CAMERA, ACT_WHEEL_NEXT, ACT_RESET, ACT_MENU, ACT_HUD,
  ACT_VIEW_TEXTURED, ACT_VIEW_ZBUFFER, ACT_VIEW_WIRE, ACT_VIEW_NORMALS_VIEW, ACT_VIEW_NORMALS_WORLD,
  ACT_DITHER, ACT_BITS_DOWN, ACT_BITS_UP, ACT_AUTOEXPOSURE, ACT_TONEMAP, ACT_EXPOSURE_DOWN, ACT_EXPOSURE_UP,
  ACT_FREE_FORWARD, ACT_FREE_BACK, ACT_FREE_LEFT, ACT_FREE_RIGHT, ACT_FREE_UP, ACT_FREE_DOWN, ACT_FREE_FAST,
  ACT_AUTOPILOT_TOGGLE, ACT_AUTOPILOT_HOLD, ACT_AUTOPILOT_STEER,
  ACT_COUNT
} ts_action;

typedef struct { const char *name; const char *label; int def[2]; } ts_action_def;
extern const ts_action_def ts_actions[ACT_COUNT];

typedef struct {
  char backend[16];               /* software | opengl | vulkan (Neustart noetig) */
  int win_w, win_h;
  int keys[ACT_COUNT][2];         /* SDL_Scancode, 0 = unbelegt */
  ts_truck_config truck;
  int color_bits, dither, tonemap, auto_exposure;
  int threads;                    /* Software-Renderer: Threads (0 = auto) */
  int fog;                        /* 0 aus, 1 leicht, 2 mittel, 3 dicht */
  int particles;                  /* Partikel an/aus */
  int shadows;                    /* Schattenkarte an/aus */
  float ap_speed;                 /* Autopilot-Tempofaktor (1 = Standard) */
  char map_path[256];             /* Standard: maps/world.map (Fallback: generierte Weltkarte) */
} ts_settings;

void ts_settings_defaults(ts_settings *s);
int  ts_settings_load(ts_settings *s, const char *path);
int  ts_settings_save(const ts_settings *s, const char *path);

/* LKW-Konfigurationsfelder (fuer Menue + Settings-Datei) */
typedef struct { const char *key, *label; int is_int; size_t off; float min, max, step; } ts_cfg_field;
extern const ts_cfg_field ts_cfg_fields[];
extern const int ts_cfg_field_count;
float ts_cfg_get(const ts_truck_config *c, const ts_cfg_field *f);
void  ts_cfg_set(ts_truck_config *c, const ts_cfg_field *f, float v);
void  ts_truck_config_sanitize(ts_truck_config *c);

/* ---------- Spiel ---------- */
typedef enum { CAM_DRIVER = 0, CAM_WHEEL, CAM_BIRD, CAM_FREE, CAM_COUNT } ts_cam_mode;
typedef enum { PAGE_NONE = 0, PAGE_MAIN, PAGE_CONFIG, PAGE_KEYS, PAGE_SETTINGS } ts_menu_page;

typedef struct {
  /* Plattform/Renderer */
  ts_platform plat;
  const ts_backend *be;
  ts_renderer *rd;
  ts_settings set;
  char settings_path[256];
  ts_render_settings rs;

  /* Welt */
  ts_map map;
  ts_map_render mr;
  ts_vehicle veh;
  ts_npc_world npcs;
  ts_npc_cb_data cb;

  /* Meshes */
  ts_mesh_id m_unit_box, m_cab, m_frame, m_trailer, m_wheel_single, m_wheel_dual, m_plate;
  ts_mesh_id m_quad; ts_tex_id t_puff;
  ts_particles ps;
  vec3 cam_pos, cam_right, cam_up;     /* fuer Billboards */
  int meshes_built;

  /* Kamera */
  ts_cam_mode cam;
  int cam_wheel;
  vec3 free_pos; float free_yaw, free_pitch;
  float bird_dist;
  float steer_in;
  vec3 bird_pos;
  float fov;

  /* Darstellung */
  ts_instance *inst; int ninst, capinst;
  ts_ui_cmd *ui; int nui, capui;
  char *uitext; size_t uitext_len, uitext_cap;
  int show_hud;
  ts_autopilot ap;
  int ap_on;                      /* Toggle-Zustand */
  int ap_steer_only;              /* nur Lenkung vom Autopiloten (Taste gehalten) */
  int ap_active;                  /* aktuell aktiv (Toggle oder Halte-Taste) */
  float fps_smooth;

  /* Menue */
  ts_menu_page page;
  int menu_sel, menu_scroll;
  int key_slot;
  int rebind_slot;                 /* -1 = nicht aktiv, sonst 0/1 */
  char status[96]; float status_time;

  int quit;
  double time_total;
} ts_game;

int ts_game_main(int argc, char **argv);

/* intern (game_menu.c) */
void ts_game_menu_update(ts_game *g, float dt);
void ts_game_menu_draw(ts_game *g);
/* UI-Helfer (game.c) */
void ui_rect(ts_game *g, float x, float y, float w, float h, float r, float gr, float b, float a);
void ui_text(ts_game *g, float x, float y, int scale, float r, float gr, float b, const char *fmt, ...);
void ts_game_respawn(ts_game *g);
void ts_game_apply_config(ts_game *g);     /* Truck neu aufbauen (Meshes + Fahrzeug) */
int  ts_action_down(const ts_game *g, ts_action a);
int  ts_action_pressed(const ts_game *g, ts_action a);
const char *ts_cam_name(ts_cam_mode m);

#endif

/* editor.h - Karteneditor (Draufsicht, gleicher Renderer wie das Spiel) */
#ifndef TS_EDITOR_H
#define TS_EDITOR_H
#include "platform/platform.h"
#include "render/render.h"
#include "game/map.h"

typedef enum { TOOL_SELECT = 0, TOOL_ROAD, TOOL_AREA, TOOL_TREE, TOOL_PREFAB, TOOL_BUILDING, TOOL_COUNT } ts_ed_tool;
typedef enum { SEL_NONE = 0, SEL_ROAD, SEL_AREA, SEL_TREE, SEL_SPAWN, SEL_PREFAB, SEL_BUILDING } ts_ed_sel_kind;
typedef enum { DRAG_NONE = 0, DRAG_POS, DRAG_YAW, DRAG_BODY } ts_ed_drag;

typedef struct {
  ts_road *roads; int nroads;
  ts_area *areas; int nareas;
  ts_tree *trees; int ntrees;
  ts_prefab *prefabs; int nprefabs;
  ts_building *buildings; int nbuildings;
  vec3 spawn_pos; float spawn_yaw;
} ts_ed_snapshot;

typedef struct {
  ts_platform plat;
  const ts_backend *be; ts_renderer *rd;
  ts_render_settings rs;
  ts_map map; ts_map_render mr;
  char path[256];

  /* Ansicht */
  float cx, cz;            /* Mittelpunkt (Welt) */
  float view_h;            /* sichtbare Hoehe in Metern */
  int W, H;                /* Fenstergroesse (px) */
  int show_grid, show_help, height_view;
  float hmin, hmax;

  /* Werkzeug / Auswahl */
  ts_ed_tool tool;
  ts_ed_sel_kind sel; int sel_idx, sel_sub;   /* sub: Strasse 0/1 Endpunkt, Flaeche 0..2 Ecke, -1 = Objekt */
  ts_ed_drag drag; float drag_wx, drag_wz;
  int npend; vec3 pend_pos; float pend_yaw; int pend_has_yaw; int chain_prev;
  vec3 area_pts[3]; int narea_pts;
  int new_tree_type;
  int new_prefab_type; float new_prefab_yaw;
  int mouse_x, mouse_y;

  /* Zustand */
  int dirty; double last_build; double time;
  ts_ed_snapshot undo[48]; int nundo;
  double last_wheel_undo;
  char status[128]; double status_time;
  int quit;

  ts_ui_cmd *ui; int nui, capui;
  char *uitext; size_t uitext_len, uitext_cap;
} ts_editor;

/* Logik (auch fuer Tests ohne Fenster nutzbar) */
void ts_ed_init_map(ts_editor *e);
void ts_ed_mouse_down(ts_editor *e, int mx, int my);
void ts_ed_mouse_move(ts_editor *e, int mx, int my);
void ts_ed_mouse_up(ts_editor *e);
void ts_ed_wheel(ts_editor *e, int mx, int my, int dy, int fast);
void ts_ed_screen_to_world(const ts_editor *e, int mx, int my, float *wx, float *wz);
void ts_ed_cancel(ts_editor *e);

int ts_editor_main(int argc, char **argv);

#endif

/* main.c - Phase 3: Renderer-Testszene (wird spaeter durch das Spiel ersetzt)
 *
 * Steuerung:
 *   WASD + Maus (rechte Taste halten)  FreeCam      Q/E runter/hoch   Shift schnell
 *   F1..F5   Ansicht: Textured / Z-Buffer / Wireframe / Normals(View) / Normals(World)
 *   F6       Dithering an/aus        F7  Auto-Exposure an/aus
 *   [ / ]    Farbtiefe pro Kanal -/+ (1..8 bit)      F8  Tonemap wechseln
 *   -/=      manuelle Exposure       ESC beenden
 * Optionen: --backend software|software_fast|opengl|vulkan   --frames N   --shot datei.ppm   --view N --bits N
 *           --demo | --map datei.map   --save-demo datei.map   --cam x y z yaw pitch
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "platform/platform.h"
#include "render/render.h"
#include "render/meshgen.h"
#include "game/map.h"
#include "game/game.h"
#include "editor/editor.h"

static int testscene_main(int argc, char **argv) {
  const char *backend_name = "software";
  const char *shot = NULL;
  int max_frames = 0, opt_view = -1, opt_bits = -1, use_map = 0, have_cam = 0;
  const char *map_file = NULL, *save_demo = NULL;
  float cam_opt[5] = {0};
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--backend") && i + 1 < argc) backend_name = argv[++i];
    else if (!strcmp(argv[i], "--frames") && i + 1 < argc) max_frames = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--shot") && i + 1 < argc) shot = argv[++i];
    else if (!strcmp(argv[i], "--view") && i + 1 < argc) opt_view = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--bits") && i + 1 < argc) opt_bits = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--demo")) use_map = 1;
    else if (!strcmp(argv[i], "--map") && i + 1 < argc) { use_map = 1; map_file = argv[++i]; }
    else if (!strcmp(argv[i], "--save-demo") && i + 1 < argc) save_demo = argv[++i];
    else if (!strcmp(argv[i], "--gen-world") && i + 1 < argc) {
      ts_map wm; ts_map_init(&wm); ts_map_make_world(&wm);
      printf(ts_map_save(&wm, argv[i + 1]) ? "Weltkarte gespeichert: %s (%d Strassen, %d Haeuser, %d Prefabs)\n" : "Fehler beim Speichern: %s\n", argv[i + 1], wm.nroads, wm.nbuildings, wm.nprefabs);
      ts_map_free(&wm); return 0;
    }
    else if (!strcmp(argv[i], "--cam") && i + 5 < argc) { have_cam = 1; for (int k = 0; k < 5; k++) cam_opt[k] = (float)atof(argv[++i]); }
  }

  if (save_demo) {
    ts_map dm; ts_map_init(&dm); ts_map_make_demo(&dm);
    printf(ts_map_save(&dm, save_demo) ? "Demo-Karte gespeichert: %s\n" : "Fehler beim Speichern: %s\n", save_demo);
    ts_map_free(&dm);
    return 0;
  }

  const ts_backend *be = ts_render_find_backend(backend_name);
  if (!be) { fprintf(stderr, "Backend '%s' nicht verfuegbar, nutze software\n", backend_name); be = &ts_backend_software; }

  ts_platform plat;
  if (!platform_init(&plat, "TruckSim", 960, 540, be->sdl_window_flags)) return 1;
  ts_renderer *rd = be->create(plat.win, plat.width, plat.height);
  if (!rd) { fprintf(stderr, "Renderer konnte nicht erstellt werden\n"); return 1; }

  /* --- Ressourcen --- */
  float *chk = tex_make_checker(64, 8, v3(0.55f, 0.6f, 0.5f), v3(0.35f, 0.42f, 0.3f));
  ts_texture_desc td = {64, 64, chk};
  ts_tex_id tex_ground = be->texture_create(rd, &td); free(chk);
  float *nz = tex_make_noise(64, v3(0.5f, 0.5f, 0.5f), 0.3f, 1234);
  td.rgb = nz; ts_tex_id tex_noise = be->texture_create(rd, &td); free(nz);

  ts_meshbuf mb; mb_init(&mb);
  mb_grid(&mb, -100, -100, 200, 200, 0.0f, 20, 20, 0.5f, v3(1, 1, 1));
  ts_mesh_id m_ground = mb_upload(&mb, be, rd);
  mb_clear(&mb);
  mb_box(&mb, v3(0, 1, 0), v3(1, 1, 1), v3(1, 1, 1), 1.0f);
  ts_mesh_id m_box = mb_upload(&mb, be, rd);
  mb_clear(&mb);
  mb_cylinder_x(&mb, v3(0, 0, 0), 0.5f, 0.4f, 24, v3(0.2f, 0.2f, 0.2f));
  ts_mesh_id m_wheel = mb_upload(&mb, be, rd);
  mb_free(&mb);

  ts_path_anim path;
  path.curve = hermite_from_endpoints(v3(-20, 1, -10), 0.5f, v3(20, 1, 20), 2.0f, 1.2f);
  path.length = hermite_length(&path.curve, 64);
  path.speed = 6.0f; path.offset = 0; path.loop = 1; path.align_to_path = 1;

  ts_instance inst[8]; int ni = 0;
  inst[ni++] = (ts_instance){m_ground, tex_ground, m4_identity(), v3(1, 1, 1), TS_INST_VISIBLE, NULL, 0, 0};
  inst[ni++] = (ts_instance){m_box, tex_noise, m4_translate(v3(5, 0, 8)), v3(1.0f, 0.5f, 0.4f), TS_INST_VISIBLE, NULL, 0, 0};
  inst[ni++] = (ts_instance){m_box, tex_noise, m4_mul(m4_translate(v3(-6, 0, 12)), m4_scale(v3(2, 3, 2))), v3(0.4f, 0.6f, 1.0f), TS_INST_VISIBLE, NULL, 0, 0};
  inst[ni++] = (ts_instance){m_box, tex_noise, m4_mul(m4_scale(v3(1.5f, 0.5f, 3.0f)), m4_identity()), v3(0.9f, 0.9f, 0.3f), TS_INST_VISIBLE, &path, 0, 0};
  inst[ni++] = (ts_instance){m_wheel, TS_INVALID, m4_translate(v3(0, 0.5f, 0)), v3(1, 1, 1), TS_INST_VISIBLE, NULL, 0, 0};
  int spin_idx = ni - 1;

  ts_map map; ts_map_init(&map);
  ts_map_render mr; memset(&mr, 0, sizeof mr);
  if (use_map) {
    if (map_file) { if (!ts_map_load(&map, map_file)) { fprintf(stderr, "Karte nicht ladbar: %s\n", map_file); ts_map_make_demo(&map); } }
    else ts_map_make_demo(&map);
    ts_map_render_build(&mr, &map, be, rd);
    printf("Karte '%s': %d Strassen, %d Flaechen, %d Baeume, %d Instanzen\n", map.name, map.nroads, map.nareas, map.ntrees, mr.ninst);
  }

  ts_render_settings set = ts_render_default_settings();
  if (opt_view >= 0 && opt_view < TS_VIEW_COUNT) set.view_mode = (ts_view_mode)opt_view;
  if (opt_bits >= 1 && opt_bits <= 8) set.color_bits = opt_bits;

  ts_scene sc; memset(&sc, 0, sizeof sc);
  memset(&sc, 0, sizeof sc);
  sc.light.dir = v3_norm(v3(0.4f, 0.8f, 0.3f));
  sc.light.color = v3(3.0f, 2.8f, 2.4f);
  sc.light.ambient = v3(0.5f, 0.6f, 0.8f);
  sc.light.sky_color = v3(1.5f, 2.2f, 3.5f);
  sc.instances = inst;

  vec3 cam = v3(0, 3, -15);
  float yaw = 0.0f, pitch = -0.1f;
  if (use_map) { cam = v3_add(map.spawn_pos, v3(0, 6, -12)); yaw = map.spawn_yaw; pitch = -0.2f; }
  if (have_cam) { cam = v3(cam_opt[0], cam_opt[1], cam_opt[2]); yaw = cam_opt[3]; pitch = cam_opt[4]; }
  double t_prev = platform_time(), t_start = t_prev, t_fps = t_prev;
  int frames = 0, fps_frames = 0;

  while (!plat.quit) {
    platform_poll(&plat);
    double now = platform_time();
    float dt = (float)(now - t_prev); t_prev = now;
    if (dt > 0.1f) dt = 0.1f;

    if (KEY_PRESSED(&plat, SDL_SCANCODE_ESCAPE)) plat.quit = 1;
    if (plat.resized) be->resize(rd, plat.width, plat.height);

    /* Debug-Hotkeys */
    SDL_Scancode fk[5] = {SDL_SCANCODE_F1, SDL_SCANCODE_F2, SDL_SCANCODE_F3, SDL_SCANCODE_F4, SDL_SCANCODE_F5};
    for (int i = 0; i < 5; i++) if (KEY_PRESSED(&plat, fk[i])) set.view_mode = (ts_view_mode)i;
    if (KEY_PRESSED(&plat, SDL_SCANCODE_F6)) set.dither = !set.dither;
    if (KEY_PRESSED(&plat, SDL_SCANCODE_F7)) set.auto_exposure = !set.auto_exposure;
    if (KEY_PRESSED(&plat, SDL_SCANCODE_F8)) set.tonemap = (set.tonemap + 1) % 3;
    if (KEY_PRESSED(&plat, SDL_SCANCODE_LEFTBRACKET) && set.color_bits > 1) set.color_bits--;
    if (KEY_PRESSED(&plat, SDL_SCANCODE_RIGHTBRACKET) && set.color_bits < 8) set.color_bits++;
    if (KEY_DOWN(&plat, SDL_SCANCODE_MINUS)) set.exposure *= (1.0f - dt);
    if (KEY_DOWN(&plat, SDL_SCANCODE_EQUALS)) set.exposure *= (1.0f + dt);

    /* FreeCam */
    if (plat.mouse_down & SDL_BUTTON(SDL_BUTTON_RIGHT)) {
      if (!plat.relative_mouse) platform_set_relative_mouse(&plat, 1);
      yaw -= plat.mouse_dx * 0.003f;
      pitch = ts_clampf(pitch - plat.mouse_dy * 0.003f, -1.5f, 1.5f);
    } else if (plat.relative_mouse) platform_set_relative_mouse(&plat, 0);
    vec3 fwd = v3(sinf(yaw) * cosf(pitch), sinf(pitch), cosf(yaw) * cosf(pitch));
    vec3 right = ts_yaw_right(yaw);
    float sp = (KEY_DOWN(&plat, SDL_SCANCODE_LSHIFT) ? 25.0f : 8.0f) * dt;
    if (KEY_DOWN(&plat, SDL_SCANCODE_W)) cam = v3_madd(cam, fwd, sp);
    if (KEY_DOWN(&plat, SDL_SCANCODE_S)) cam = v3_madd(cam, fwd, -sp);
    if (KEY_DOWN(&plat, SDL_SCANCODE_D)) cam = v3_madd(cam, right, sp);
    if (KEY_DOWN(&plat, SDL_SCANCODE_A)) cam = v3_madd(cam, right, -sp);
    if (KEY_DOWN(&plat, SDL_SCANCODE_E)) cam.y += sp;
    if (KEY_DOWN(&plat, SDL_SCANCODE_Q)) cam.y -= sp;

    float aspect = (float)plat.width / (float)(plat.height > 0 ? plat.height : 1);
    sc.camera.znear = 0.1f; sc.camera.zfar = 500.0f;
    sc.camera.view = m4_look_at(cam, v3_add(cam, fwd), v3(0, 1, 0));
    sc.camera.proj = m4_perspective(60.0f * TS_DEG2RAD, aspect, sc.camera.znear, sc.camera.zfar);
    sc.camera.pos = cam;
    sc.instances = use_map ? mr.inst : inst;
    sc.ninstances = use_map ? mr.ninst : ni;
    sc.time = (float)(now - t_start);
    sc.dt = dt;

    inst[spin_idx].transform = m4_mul(m4_translate(v3(0, 0.5f, 0)), m4_rot_x(sc.time * 3.0f));

    be->render(rd, &sc, &set);
    frames++; fps_frames++;

    if (now - t_fps >= 1.0) {
      int tin, tdr; float ex;
      be->stats(rd, &tin, &tdr, &ex);
      char title[200];
      snprintf(title, sizeof title, "TruckSim [%s] %d fps | tris %d/%d | %dbit dither=%d | exp %.2f%s",
               be->name, fps_frames, tdr, tin, set.color_bits, set.dither, ex, set.auto_exposure ? " (auto)" : "");
      SDL_SetWindowTitle(plat.win, title);
      fps_frames = 0; t_fps = now;
    }
    if (max_frames && frames >= max_frames) break;
  }

  if (shot && be->screenshot) {
    if (be->screenshot(rd, shot)) printf("Screenshot: %s\n", shot);
  }
  if (use_map) { ts_map_render_free(&mr); ts_map_free(&map); }
  be->destroy(rd);
  platform_shutdown(&plat);
  return 0;
}

int main(int argc, char **argv) {
  for (int i = 1; i + 1 < argc; i++) {   /* Kartengeneratoren ohne Fenster */
    if (!strcmp(argv[i], "--save-demo") || !strcmp(argv[i], "--gen-world")) {
      ts_map wm; ts_map_init(&wm);
      if (argv[i][2] == 's') ts_map_make_demo(&wm); else ts_map_make_world(&wm);
      int ok = ts_map_save(&wm, argv[i + 1]);
      printf(ok ? "Karte gespeichert: %s (%d Strassen, %d Haeuser, %d Prefabs, %d Flaechen)\n" : "Fehler beim Speichern: %s\n",
             argv[i + 1], wm.nroads, wm.nbuildings, wm.nprefabs, wm.nareas);
      ts_map_free(&wm);
      return ok ? 0 : 1;
    }
  }
  for (int i = 1; i < argc; i++)
    if (!strcmp(argv[i], "--testscene")) return testscene_main(argc, argv);
    else if (!strcmp(argv[i], "--editor")) return ts_editor_main(argc, argv);
  return ts_game_main(argc, argv);
}

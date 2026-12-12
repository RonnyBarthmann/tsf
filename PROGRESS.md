# PROGRESS

## Aktueller Stand
Phasen 0-5 FERTIG + getestet: Build, Mathe, SW-Renderer, SDL-Plattform, Map (Meshing, Query, Tracks), Physik (vehicle, collide, npc).
Tests: ./build/trucksim --demo [--cam x y z yaw pitch --view N --shot f.ppm] (SDL_VIDEODRIVER=dummy fuer headless);
       ./build/simtest accel|steer|npc [empty|notrailer]  (Physik headless).
Phase 6 (Spiel) siehe TODO.md "Phase 6 - Detailplan".

## Naechster Schritt
Phase 6a: UI-Overlay (ts_ui_cmd + Font) im Renderer, dann 6b..6e. Danach Phase 7 (Editor), 8 (GL/VK).

## Design-Entscheidungen
- Sprache: C11, nur SDL2 Pflicht; OpenGL/Vulkan optional (CMake prueft Existenz von gl_renderer.c/vk_renderer.c + find_package).
- Include-Pfad ist `src/` -> `#include "core/tsmath.h"`, `"render/render.h"`.
- Backend = Funktionstabelle ts_backend (render.h). render() zeichnet UND praesentiert. screenshot() fuer Tests.
- Interner Farbraum: float RGB linear (HDR). Exposure + Tonemap + sRGB + Floyd-Steinberg-Dithering erst im Post-Schritt.
  Debug-Modi (zbuffer/normals/wire) umgehen Exposure/Tonemap/Gamma, Dithering/Bittiefe gilt aber weiter.
- Koordinaten: rechtshaendig, Y oben, Meter. Kamera blickt -Z im View-Space. Front-Face = CCW im NDC.
  Yaw A: Vorwaerts = (sin A, 0, cos A), rechts = (-cos A, 0, sin A) (KORRIGIERT). Positiver Yaw = Linkskurve.
  Strassen-Quads: mb_quad(aL, aR, bR, bL) mit L = -right-Seite ist CCW von oben.
- mat4 spaltenweise, Zugriff M4(mat,row,col).
- Strassen: hermite3 zwischen (Pos, Yaw) Endpunkten (hermite_from_endpoints / hermite_eval / hermite_right).
- Pfad-Animation: ts_path_anim + ts_path_eval (render.c), identisch fuer alle Backends.
- Z-Buffer-Ansicht: set.zbuf_height_mode=1 -> Helligkeit nach Welt-Hoehe (Editor), sonst nach Tiefe.
- Arbeitsverzeichnis: /home/claude/trucksim ; Build: cmake -S . -B build && cmake --build build -j
- SDL2 dev ist im Sandbox installiert (apt install libsdl2-dev) - bei neuer Session evtl. erneut noetig.

## Log
- Session 1: Planung, Build, Mathe, Renderer (Software) + Plattform + Testszene, getestet.

## Physik-Design (Phase 5)
- Fester Substep 1/240 s. Starrkoerper (ts_body): Traktor + Auflieger. Raeder = Spin-DOF (omega) + Federbein (Raycast gegen ts_map_query-Hoehenfeld).
- Reifen: kombinierter Schlupf (Kappa, tan Alpha) -> F = mu*Fz*sin(1.4*atan(2.07*s)); Rad-Spin implizit linearisiert (kx), Bremse klemmt bei 0.
- Antrieb: Motor(rpm, Drehmomentkurve aus Leistung/maxrpm), Kupplung (locked/slip Modus), Getriebe (auto), Diff offen = gleiches Moment je Rad
  (Rad in der Luft -> Kraft geht verloren), Diff-Sperre = Winkelimpuls-Mittelung der Gruppe.
- Auflieger: Kugelgelenk (Impuls-Constraint) + Roll-Feder an der Sattelkupplung.
- Tire-Frame: wheel fwd = body fwd auf Bodenebene projiziert, gedreht um Normale um Lenkwinkel; right = fwd x n.
- Session 2 ('.'-Fortsetzung): Physik komplett (vehicle: implizite Kupplung, Rad-Spin implizit, Auto-Getriebe nach Raddrehzahl), collide, npc.
- Physik-Hinweise: Steuerung steer +1 = rechts (Lenkwinkel intern + = links). Collide-Callback v->collide_cb wird pro 1/240-Substep gerufen (ts_npc_player_callback, ts_npc_cb_data{w,m,v}).
- Fahrzeug-Koerperraum: Ursprung = Schwerpunkt, +Z vorn, +Y oben, links = +X. Radanker v->wheels[i].local_attach; ts_vehicle_wheel_matrix(v,i) fuer Darstellung.
- Session 3: Phase 6 FERTIG (game.c/game_menu.c/game_settings.c, HUD, 4 Kameras, Keybinds, settings.cfg, Menue; --page N zeigt Menueseite). Naechster Schritt: Phase 7 Editor (src/editor/editor.[ch]), dann Phase 8 GL/VK.
- Session 3: Phase 7 Editor FERTIG (--editor, --ed-test fuer Selbsttest). Naechster Schritt: Phase 8 gl_renderer.c / vk_renderer.c.
- Session 3: Phase 8: OpenGL-Backend FERTIG (gl_renderer.c; HDR-FBO RGBA32F, GPU-Auto-Exposure via 64x64-Log-Lum-Pass, Tonemap/sRGB/Quantisierung im Post-Shader, Bayer-8x8-Dithering statt Floyd-Steinberg, UI per Font-Atlas; Test: LIBGL_ALWAYS_SOFTWARE=1 xvfb-run ./build/trucksim --backend opengl --shot x.ppm).
  Vulkan: nicht umgesetzt (keine Header im Sandbox). Fix: Flaechen 3 cm unter Strassen gelegt (Z-Fighting im SW-Renderer), Basisboden 80x80 Raster.
  Offen/Polish: Vulkan, Kreuzungen/Mehrspur, Baumkollision fuer Waldbaeume, Fahrerkamera-Motorhaube, Menue-Eintrag fuer Editor (aktuell --editor).
- Fahrersicht blendet Kabine aus (Innenansicht). Hinweis: Spiel speichert settings.cfg beim Beenden (auch --bits/--backend Overrides).
- Session 3: Mehrspur (Markierungen als Geometrie, Spurversatz mit Mittellinie dv), Kreuzungen (>=3 Enden -> Flaeche, NPC-Abbiegen), ts_map_split_road + Editor-Taste K, maps/junction.map. Offen: Baumkollision Wald, Editor-Menueeintrag, Vulkan.
- Session 4: Weltkarte (generator.c: 4 Staedte, Autobahnring aus Prefabs, Waldguertel), Haeuser (ts_building, Mesh+Kollision), Prefabs (prefab.c: gerade/Kurve/Auffahrt/Abfahrt, im Editor platzierbar), Editor-Tools F/U, --gen-world, simtest world. Standardkarte = Welt, --demo = alte Demo.

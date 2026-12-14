# TODO – Truck Simulator (C)

REGEL: Nach jedem Arbeitsschritt hier Haken setzen und PROGRESS.md aktualisieren.
Ein "." vom Nutzer = "abgewürgt, mach weiter": zuerst PROGRESS.md + TODO.md lesen,
dann beim ersten offenen Punkt fortfahren.

## Phase 0 – Gerüst
- [x] Verzeichnisstruktur (src/core, src/render, src/physics, src/game, src/editor, src/platform)
- [x] CMakeLists.txt (SDL2 Pflicht; OpenGL/Vulkan optional per find_package)
- [x] Makefile (Fallback, nur Software-Renderer + SDL2 via pkg-config)
- [x] README.md
- [x] PROGRESS.md

## Phase 1 – Mathe
- [x] src/core/vec.h  (vec2, vec3, vec4)
- [x] src/core/mat4.h
- [x] src/core/quat.h
- [x] src/core/spline.h (Hermite mit Position + Rotation A)

## Phase 2 – Renderer
- [x] src/render/render.h (Backend-Interface: Funktionstabelle, Mesh-Tabelle, Szene, Kamera, Settings)
- [x] src/render/sw_raster.c (Dreiecks-Rasterizer, Perspektiv-korrekt, Z-Buffer)
- [x] src/render/sw_pipeline.c (Mesh -> Szene/Anim -> VS -> Clip -> Viewport -> Cull -> Raster)
- [x] Float-Framebuffer (HDR RGB) + Auto-Exposure + Tone Mapping
- [x] Dithering (Fehlerdiffusion, Bit-Tiefe 1..8 einstellbar)
- [x] Debug-Modi: Textured, ZBuffer, Wireframe, Normals(View), Normals(World)
- [x] Texturen (prozedural erzeugt, kein Asset-Zwang)
- [x] Pfad-Animation (Objekte folgen Spline, einmal definiert)

## Phase 3 – Plattform
- [x] src/platform/platform_sdl.c (Fenster, Event, Input, Present)
- [x] src/main.c + Test-Szene (rotierender Würfel/Boden)

## Phase 4 – Map
- [x] src/game/map.h/.c (Objekte: Road, Area, Tree; Text-Format laden/speichern)
- [x] Straßen-Meshing (Hermite, Spuren, Straßentyp)
- [x] Flächen-Meshing (Wiese/Wald/Erde/Schotter, Baumdichte)
- [x] Höhenfunktion (Terrain-Query für Physik)
- [x] Tracks + NPC-Pfade

## Phase 5 – Physik
- [x] src/physics/body.h/.c (Starrkörper, Integration)
- [x] Radaufhängung (Feder/Dämpfer, Raycast zum Boden)
- [x] Reifenmodell (Längs-/Querschlupf, Haftgrenze)
- [x] Antriebsstrang (Motorkurve, Kupplung, Getriebe, Differenzial/Sperre)
- [x] Lenkung
- [x] Auflieger-Kupplung (Sattelzapfen als Gelenk)
- [x] NPC: Schienenmodus + Aktivierung bei Kollision, vereinfachte Physik (npc.[ch])
- [x] Kollision (OBB vs OBB, einfach) (collide.[ch]); Baeume: nur explizite map->trees

## Phase 6 – Spiel
- [x] Kameras: Fahrer, Rad, Vogel, FreeCam
- [x] Tastenbelegung (konfigurierbar)
- [x] Debug-Hotkeys: Render-Modus, Bit-Tiefe, Exposure
- [x] LKW-Konfiguration (Leistung, Masse, max. RPM, Getriebe, Reifen ...)
- [x] Settings-Datei (Backend-Wahl, Neustart nötig)
- [x] Einfaches Menü

## Phase 7 – Editor
- [x] Top-Down-Kamera
- [x] Straße platzieren/ziehen/drehen/Attribute
- [x] Fläche platzieren/ziehen/Attribute
- [x] Höhe per Mausrad
- [x] Z-Buffer-Ansicht
- [x] Speichern/Laden

## Phase 8 – Backends
- [x] OpenGL-Backend (optional) - src/render/gl_renderer.c, GL 3.3 core, getestet mit Mesa/llvmpipe unter Xvfb
- [ ] Vulkan-Backend (optional) - NICHT umgesetzt: im Sandbox fehlen die Vulkan-Header (nicht kompilier-/testbar). Schnittstelle identisch; CMake nimmt src/render/vk_renderer.c automatisch auf, sobald es existiert + Vulkan gefunden wird.


## Hinweis
Mathe liegt komplett in src/core/tsmath.h (vec/mat4/quat/Hermite), Hilfen in src/core/util.[ch].
Renderer-Interface: src/render/render.[ch]. Software-Backend kommt als EIN File src/render/sw_renderer.c.
- [x] Multithreading des SW-Rasterizers (core/threadpool, Dreiecksliste + Zeilenbaender, parallele Post-Pipeline; --threads N, Menue)
- [x] Nebel (exponentiell, SW + GL; Menue/--fog 0..3)
- [x] Schatten (Schattenkarte um den Truck, SW 1024^2 / GL 2048^2 mit HW-PCF; Menue/--shadows 0|1, Standard aus)
- [x] Partikel (Alpha-Blend-Instanzen: Reifenqualm bei Schlupf, Staub abseits Asphalt, Auspuff; --particles 0|1)
- Screenshot-Test: SDL_VIDEODRIVER=dummy ./build/trucksim --frames 30 --view N --bits N --shot x.ppm
- Map: Dateien src/game/map.[ch], map_mesh.c; Demo: ./build/trucksim --demo (maps/demo.map via --save-demo). Tracks: ts_map_track_path/ts_map_next_track (NPC-Spawning kommt in Phase 6).
- Polish offen: Fahrbahnmarkierung nur fuer 1+1 Spuren; Kreuzungen/Mehrspur; Baum-Kollision; Spatial-Grid fuer ts_map_query (aktuell linear).
- Physik: vehicle.[ch] + tests/simtest.c (./build/simtest accel|steer [empty|notrailer]) FERTIG+getestet. Offen: collide.[ch], npc.[ch], Baum-Kollision (nur explizite map->trees), ABS (optional).

## Phase 6 – Detailplan (Reihenfolge)
- [x] 6a UI-Overlay im Renderer: ts_ui_cmd (rect/text) in ts_scene, 6x10-Bitmapfont (src/render/font.h, aus PIL generiert), SW-Backend zeichnet nach Post
- [x] 6b src/game/game.[ch]: Fahrzeug-Meshes, Instanzen (Map+Truck+NPC), Kameras, Eingabe, HUD
- [x] 6c Tastenbelegung (Actions, settings.cfg laden/speichern, Rebinding im Menue)
- [x] 6d Menue: Hauptmenue, LKW-Konfiguration (alle ts_truck_config-Werte), Einstellungen (Backend -> Neustart)
- [x] 6e main.c auf Spiel umstellen (Testszene als --testscene behalten)

## Phase 7 – Editor: FERTIG (src/editor/editor.[ch], Start: ./build/trucksim --editor [--map f.map] [--demo])

## Autopilot: FERTIG (src/game/autopilot.[ch])
- [x] Strassengraph, Sackgassen-Pruning, Routenwahl nur ueber endlos befahrbare Spuren
- [x] Pure-Pursuit-Lenkung, Tempoprofil (schnell geradeaus, Bremsrampe vor Kurven, langsamer in Kurven)
- [x] Tasten: P = Autopilot Toggle, O = Autopilot solange gehalten (umbelegbar); Test: ./build/simtest autopilot 1500

## Backend "software_fast" (src/render/swfast_renderer.c)  -- Plan
Ziel: maximal schneller reiner Software-Renderer; Optik darf "nach Software aussehen" (Nearest-Texturen, ungenaue Farben/Blending,
Gouraud-Licht, geordnetes Dithering). KEINE Aufloesungs-Tricks. Alle Optimierungen nur in der Renderpipeline (Backend-Schnittstelle unveraendert).
Architektur: Vertex->Dreiecks-Setup (Ebenengleichungen) -> Binning in 64x64-Tiles -> parallele Tile-Jobs (Clear/Raster/Resolve), kein Vollbild-Float-FB:
 - Pixelformat im Tile-FB: 3x10 Bit in uint32, Gamma-2-Domaene (sqrt): Textur(8 Bit sqrt) * Licht(sqrt) = 1 Multiplikation je Kanal, keine LUT im Raster-Loop
 - Textur: nearest, Mip-Level je 16-Pixel-Segment (aus analyt. Gradienten), pow2-Texturen, 8 Bit/Kanal sqrt-kodiert
 - Perspektive: exakt an Segmentgrenzen (16 px), affin dazwischen (Fixed-Point u/v/Licht); Nebel + Schatten ebenfalls je Segment
 - Beleuchtung je Vertex (Gouraud, Lichttabelle), Schatten: Schattenkarte, 2x2-PCF an Segmentgrenzen
 - Resolve: 1024-LUT (Exposure+Tonemap+sRGB), Bayer-8x8 Dithering + Bit-Reduktion, Auto-Exposure aus Subsampling
 - Debug-Modi (Z-Buffer, Wireframe, Normalen) ueber dieselben Tile-Pfade, Identitaets-LUT
Schritte:
- [x] S1 Geruest: Backend registrieren (render.c, Menue, CLI), Mesh/Textur-Upload, Fenster/Present, Clear
- [x] S2 Geometrie: Vertex-Stufe, Clipping, Culling, Dreiecks-Setup, Binning
- [x] S3 Tile-Rasterizer: Flat/Textur/Gouraud + Resolve/Dither -> Textured-Modus lauffaehig, Vergleich mit "software"
- [x] S4 Modi: Z-Buffer, Normalen, Wireframe; Nebel; Blend (Partikel); UI-Overlay; Auto-Exposure
- [x] S5 Schatten
- [x] S6 Optimierung: Profiling, parallele Geometrie, Inner-Loop-Feinschliff, Benchmark vs "software"
- [x] S7 Tests (alle Modi, Bits, Dither, Threads), Doku (README), Commit/Push

# TruckSim (tsf)

Ein Truck-Simulator in C11 als ein zusammenhängendes Projekt: eigener Software-Renderer,
optionaler OpenGL-Backend, eigene Physik-Engine, Spiellogik mit Menü und ein Karteneditor.
Hauptziel ist Debian/Ubuntu (GNOME/KDE, X11/Wayland), der Code ist aber so portabel wie möglich gehalten.

## Funktionen

**Renderer** (`src/render/`)
- Software-Renderer als Standard, einzige Abhängigkeit ist SDL2 (nur zur Ausgabe).
- Pipeline: Mesh-Tabelle → Szene/Pfad-Animation → Vertex-Shader → Clipping → Viewport → Backface-Culling → Rasterizer mit Pixel-Shader → Post-Processing.
- Helligkeit wird als HDR-Float gerechnet. Erst am Ende: Belichtung (Auto-Exposure/Eye Adaptation), Tonemapping (Clamp/Reinhard/ACES), sRGB-Umwandlung.
- Dithering per Fehlerdiffusion (Floyd-Steinberg) mit einstellbarer Farbtiefe 1–8 Bit pro Kanal (Retro-Look).
- Debug-Ansichten: Textur, Z-Buffer, Wireframe, Normalen (View-Space), Normalen (World-Space).
- OpenGL-3.3-Backend (`gl_renderer.c`) als Drop-in: wird nur gebaut, wenn OpenGL gefunden wird. Dort ist das Dithering geordnet (Bayer) statt Fehlerdiffusion.
- Vulkan-Backend: noch nicht implementiert. Die Schnittstelle (`ts_backend`) ist vorbereitet, CMake nimmt `src/render/vk_renderer.c` automatisch auf, sobald es existiert und Vulkan gefunden wird.

**Physik** (`src/physics/`)
- Starrkörper für Zugmaschine und Auflieger (Sattelkupplung), Radaufhängung mit Federn/Dämpfern/Stabilisator.
- Reifenmodell mit kombiniertem Schlupf, Antriebsstrang mit Motorkennlinie, Kupplung, 12-Gang-Automatik, offenem Differenzial und Differenzialsperre. Ein Rad in der Luft verliert ohne Sperre die Antriebskraft, Räder können durchdrehen.
- Lenkung wirkt nur auf die Vorderräder, der Auflieger zieht zurück.
- NPC-Fahrzeuge fahren „auf Schienen“ (Hermite-Pfade), bis sie berührt werden, dann simulierte Physik.

**Spiel** (`src/game/`)
- Mehrspurige Straßen (bis 3 Spuren je Richtung, Markierungen automatisch) und Kreuzungen/Einmündungen (ab 3 zusammentreffenden Straßenenden entsteht eine Kreuzungsfläche; NPCs biegen dort ab). Im Editor teilt `K` eine Straße für Einmündungen; `maps/junction.map` ist ein Beispiel.
- Standardkarte (prozedural, `ts_map_make_world`): vier Städte mit Straßengitter, Häusern (mit Kollision) und Waldgürtel, verbunden durch einen Autobahnring. Als Datei: `./build/trucksim --gen-world maps/world.map`; die kleine Rundkurs-Demo gibt es mit `--demo`.
- Autobahn-Prefabs (`src/game/prefab.c`): Gerade (Länge einstellbar), Kurve (Winkel/Radius), Auffahrt, Abfahrt. Je zwei baulich getrennte Richtungsfahrbahnen; im Editor platzierbar und aneinander anschließbar.
- Karte = Objektliste: Straßensegmente als Hermite-Spline zwischen zwei Endpunkten (X, Y, Z + Drehung), Spuren per Versatz von der Mitte, Dreiecksflächen (Wiese/Wald/Erde/Schotter, Baumdichte), Einzelbäume.
- Menü: Tastenbelegung (je zwei Tasten pro Aktion), LKW-Konfiguration (Leistung, Gewicht, max. Drehzahl, Getriebe …), Grundeinstellungen (Backend, Auflösung, Farbtiefe …).
- Vier Kameras: Fahrer, Rad, Vogelperspektive, FreeCam.

**Karteneditor** (`src/editor/`)
- Draufsicht, gleicher Renderer wie das Spiel. Straßen (als Klickkette), Flächen und Bäume setzen, Punkte ziehen, Richtung drehen, Attribute ändern.
- Mausrad ändert die Höhe (Y) des angefassten Punktes; Z-Buffer-Ansicht zeigt die Höhe als Helligkeit.
- Prefabs (`F`: Autobahn-Segmente, rasten am Ausgang des letzten Segments ein) und Häuser (`U`) setzen/verschieben/drehen, Attribute per Tastatur.
- Undo, Speichern, Laden.

## Bauen

```
sudo apt install build-essential cmake libsdl2-dev     # optional: libgl-dev für OpenGL
cmake -S . -B build && cmake --build build -j
```

Alternativ nur mit Make (nur Software-Renderer): `make`.

Zusätzlich entsteht das Testprogramm `simtest` (Physik ohne SDL): `./build/simtest accel|steer|npc [empty|notrailer]`.

## Starten

```
./build/trucksim                       # Spiel
./build/trucksim --backend opengl      # OpenGL statt Software-Renderer
./build/trucksim --map maps/demo.map
./build/trucksim --editor [--map datei.map] [--demo]
```

Weitere Optionen: `--frames N --shot out.ppm` (Screenshot, auch ohne Fenster mit `SDL_VIDEODRIVER=dummy`),
`--view 0..4`, `--bits 1..8`, `--camera 0..3`, `--cam x y z yaw pitch`, `--page N`, `--save-demo datei.map`, `--testscene`.
Einstellungen stehen in `settings.cfg` und werden beim Beenden gespeichert.

## Standardsteuerung

| Taste | Aktion |
|---|---|
| W/S, Pfeile | Gas / Bremse |
| A/D | Lenken |
| E / Q | Schalten (R-N-D) |
| Leertaste / X | Handbremse / Differenzialsperre |
| C / V | Kamera wechseln / Radkamera |
| R | LKW zurücksetzen |
| Esc oder Tab | Menü |
| F1–F5 | Ansicht: Textur, Z-Buffer, Wireframe, Normalen (View/Welt) |
| F6, `[` `]` | Dithering, Farbtiefe |
| F7, F8, `-` `=` | Auto-Belichtung, Tonemapping, manuelle Belichtung |

Alle Tasten lassen sich im Menü ändern. Im Editor zeigt `H` die Hilfe.

## Projektstand

Siehe `TODO.md` und `PROGRESS.md`. Offen sind u. a. das Vulkan-Backend, Kollision mit Waldbäumen sowie ein Menüeintrag für den Editor.

## Lizenz

GNU General Public License, Version 3 oder neuer (siehe `LICENSE`).

### Renderer-Optionen

- Der Software-Renderer rastert parallel (Zeilenbaender, Thread-Pool); Anzahl via `--threads N` oder Menue (0 = alle Kerne).
- Nebel (`--fog 0..3`), Schatten (`--shadows 0|1`, Schattenkarte um den Truck; im SW-Renderer teuer, daher Standard aus) und Partikel (`--particles 0|1`: Reifenqualm, Staub, Auspuff) sind auch im Einstellungsmenue schaltbar und funktionieren in SW und OpenGL.
- Autopilot-Tempo (Faktor) im Einstellungsmenue; `I` = Autopilot lenkt nur, Gas/Bremse bleiben manuell.
- Standardkarte: `maps/world.map`.

### Autopilot

`P` schaltet den Autopilot um, `O` aktiviert ihn nur solange die Taste gehalten wird (beide umbelegbar). Er folgt der Fahrspur, faehrt auf Geraden schnell, bremst vor Kurven und waehlt an Abzweigen nur Wege ohne Sackgasse. Manuelles Bremsen/Lenken schaltet den Toggle-Modus ab.

## Backend `software_fast`

Stark optimierter Software-Renderer (`--backend software_fast`, auch im Einstellungsmenü): 64×64-Tile-Pipeline mit
Thread-Pool, Nearest-Neighbour-Texturen (sqrt-kodiert, Mip pro 16-Pixel-Segment), Fixed-Point-Interpolation,
Per-Vertex-Licht, ungefilterte Schatten-Lookups, 10-Bit-Gamma-Framebuffer, LUT für Belichtung/Tonemapping/sRGB und
Bayer-Dithering. Unterstützt alle Ansichten (F1–F5), Nebel, Schatten, Partikel/Blending, UI, Auto-Belichtung und
Farbtiefe. Typisch ca. 5× schneller als `software` (960×540, 2 Kerne: ~5 ms vs. ~27 ms); `TS_PROF=1` gibt Phasenzeiten aus.

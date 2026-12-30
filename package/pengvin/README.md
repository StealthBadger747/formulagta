# Formula GTA for PengVIn

For Grand Theft Auto VI, game build 1.0.2.1 on Linux with PengVIn.

Your opponents in road races drive for themselves: a practised racing line,
real braking points, room for the car beside them, and no speeding up when
they fall behind. Nothing about their cars is changed, except in Verstappen
mode, which says so.

## Install

1. Close the game and the launcher.
2. Copy the `race_ai` folder from this package into PengVIn's mods folder
   (`title.mods` in `~/.config/PengVIn/config.toml`, or pick one in the
   Launcher's **Mods** tab). The folder contains `mod.toml`, `race_ai.so` and
   the bundled `race_ai/` settings, car catalog and courses.
3. Enable **Formula GTA** in the Launcher's **Mods** tab.
4. Start the game and press **F12** to open the settings overlay.

## Settings

Press **F12** in the game. Arrow keys choose and change, Enter toggles,
R resets, Esc or Backspace closes, and a left click or drag also works.
The overlay is drawn with PengVIn's overlay and mouse pointer.

- **Disable catch-up** — On is fair: only driving decides the race.
- **Better Drivers** — On: the mod drives your opponents. Off: the game does.
- **Verstappen mode** — Cheats, and says so. Needs catch-up disabled.
- **Difficulty** — Very Easy, Easy, Medium or Hard.
- **Fine-tune** — Pace and aggression sliders.

Changes count at once, also in the middle of a race. Settings are saved to
`.pengvin/data/race_ai/live_controls.json` in PengVIn's folder. On first run
the bundled `race_ai.json`, `track_guide.json`, `car_catalog.json` and
`tracks/` are copied there; edit the files in that data folder to change
calibration defaults. To play your own sound when switching Verstappen mode
on, put `verstappen.mp3`, `.m4a` or `.wav` beside `live_controls.json` in
the same data folder. PengVIn's audio decoder (libsndfile) is used.

## Problem reports

Press F12, switch on **Record for a problem report**, and race until it
happens, then switch it off again. The zip is written to
`.pengvin/data/race_ai/reports`. Attach it to the report at
https://github.com/pancakeofwallst/formulagta/issues and say which race it
was, which car you drove and what went wrong. `probe.log` is beside the
settings in the data folder.

## Where it works

Practised lines: 17 road courses, among them the Gellhorn circuits and the
Vice City street races. Any other road race is learned while you race there.
Dirt races and motorcycles: the game's own drivers ride, without catch-up
and more careful around you.

Credits: worldsmith by worldsmithh, whose public work showed how to reach the
game's own functions. Free software under the GNU GPL, version 3 or later.

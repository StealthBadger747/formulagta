# Linux / PengVIn

Formula GTA builds as a native Linux x86-64 shared library (`.so`) for
PengVIn's native mod ABI v1, while the Windows `race_ai.dll` build and its
launchers are unchanged. Both builds target only game build **1.0.2.1**; the
Linux entry refuses to load if the title image, CodeView identity or code
fingerprints differ.

## Build

```sh
cmake -S src -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

This produces `build/race_ai.so`. It needs GCC or Clang with C++17 and CMake
3.20+. The PengVIn ABI header is vendored at
`src/third_party/pengvin/pengvin_mod.h` (MIT; see `THIRD_PARTY_NOTICES.md`),
so building does not require a PengVIn checkout.

To make the PengVIn package:

```sh
python3 tools/pack_pengvin.py build/race_ai.so
```

`dist/FormulaGTA-<version>-pengvin.zip` contains a `race_ai/` package folder
with `mod.toml`, `race_ai.so`, `README.md` and the bundled data folder
`race_ai/`. Extract it into PengVIn's mods folder and enable it in the
Launcher's Mods tab.

## How the port is arranged

The game logic, the hooks, the settings screen's behaviour and the worker are
the same source as on Windows. Only the `*_pengvin.cpp` files are for PengVIn;
each has a `*_win32.cpp` beside it. `AGENTS.md` lists them and the rules for
keeping both builds alike.

- **Entry:** `pengvin_entry.cpp` exports only `pengvin_mod_entry` (a linker
  version script hides every other symbol). It checks the host ABI and the game
  build, starts the worker and passes the host's callbacks on.
- **Hooks:** the gateways are the same Win64 code on both systems. Here they
  are in memory from `code.near_alloc` and go in and out with
  `code.patch_paused`, which checks the expected bytes. The C++ functions they
  call are compiled with `__attribute__((ms_abi))`.
- **Scripts:** the Windows build hooks the script interpreter. PengVIn uses the
  same places for its script tick and native watches, so here the mod asks
  PengVIn (`native_watch`) to report the natives it needs: the five that show
  where the player's car is and where checkpoints are put on the map. PengVIn
  can share these with other mods.
- **Settings screen:** drawn on the PengVIn overlay. While open it takes
  PengVIn's focus, shows the cursor and blocks the game's input.

## Data folder

On Windows the data directory is `race_ai/` beside `race_ai.dll`. On Linux
the mod's writable folder is PengVIn's data directory
(`.pengvin/data/race_ai/` under PengVIn's folder). At first start the bundled
`race_ai.json`, `track_guide.json`, `car_catalog.json` and `tracks/` from
`<mod folder>/race_ai/` are copied there without overwriting existing files.
Settings, learned courses, `probe.log`, `live_controls.json`, `car_grip.json`
and `reports/` live there. Put `verstappen.mp3`, `.m4a` or `.wav` beside
`live_controls.json` to use a custom Verstappen-mode sound.

## Known differences from Windows

- The Linux settings UI is a PengVIn overlay, not a separate OS window; it is
  modal while open and does not support dragging the panel.
- Custom sounds are decoded by PengVIn's host audio decoder (libsndfile);
  formats it cannot decode (for example `.m4a` on some installs) are silent.
- Diagnostic logs have no script ticks, and only the natives the mod knows by
  name instead of every call.
- If another mod changes the script interpreter in a way PengVIn does not know,
  PengVIn ends the watches. The mod then does not see checkpoints or the
  player's car. `probe.log` says `native_hook_failed`, or PengVIn's own log says
  that the watches ended.
- The game itself can crash in its audio mixer, at
  `game_scarlett_master.exe+0x4e5984b` (read of `0x40`). It is reported without
  this mod and in other launchers too, so look for that address in PengVIn's
  `crashes.log` before looking for the cause here.
- The port still needs a race in PengVIn to confirm how it behaves there.

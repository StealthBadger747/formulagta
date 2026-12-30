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

- `src/core` is unchanged portable game logic.
- `src/probe/include/race_ai/probe/platform.hpp` and
  `src/probe/src/platform.cpp` are the platform seam: clocks, files, guarded
  title memory, guarded atomics, and PengVIn host access.
- `inline_detour.cpp` and `interpreter_tap.cpp` keep the original Win64
  gateway design. On Windows they still use `VirtualAlloc`/`VirtualProtect`
  and thread suspension; on Linux they build the same gateway in a page from
  `code.near_alloc`, protect it with `code.near_protect`, and patch/restore
  through `code.patch_paused` with expected bytes. The callbacks entered by
  generated Win64 code are compiled with `__attribute__((ms_abi))`, and the
  gateway reserves Win64 shadow space so SysV C++ code can run safely.
- `src/probe/src/pengvin_entry.cpp` exports only `pengvin_mod_entry` (a linker
  version script hides every other symbol). It checks the host ABI, validates
  build 1.0.2.1, registers the overlay/input/shutdown callbacks and starts the
  probe worker thread.
- `plugin.cpp` uses the portable platform helpers for file polling, atomic
  writes, timestamps and guarded reads instead of Win32 APIs. On Linux the
  title base comes from `host->title_base` (no process scanning).
- The settings screen (`ingame_menu.cpp`) uses `menu_view` unchanged and a
  PengVIn overlay canvas on Linux, with `on_key`/`on_mouse` and mouse pointer
  positions. While open it takes PengVIn focus, shows the cursor and blocks
  title input. Saving uses `live_controls.json` in the mod's data folder.
- `max_sound.cpp` uses Media Foundation on Windows and
  `host->audio.clip_play_file` (libsndfile) on Linux.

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
- The Linux port has been built and its host/detour seams checked with a mock
  host; it still needs a race in PengVIn to validate runtime behavior.

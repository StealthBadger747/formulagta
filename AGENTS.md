# Formula GTA: notes for contributors and coding agents

A mod for the road races of GTA VI, game build **1.0.2.1** only. One source gives two native builds:

| | Windows | Linux |
|---|---|---|
| File | `race_ai.dll` | `race_ai.so` |
| Loaded by | any of the DLL launchers in `README.md` | PengVIn, native mod ABI 1.6 or newer |
| Compiler in CI | MSVC | GCC on Ubuntu 24.04 |
| Entry point | `dll_entry.cpp` | `pengvin_entry.cpp` |

`CLAUDE.md` only imports this file. Edit this one. It is an import and not a symlink because Git on Windows checks symlinks out as plain text files unless that is set up.

## Goals

1. **Both builds behave the same.** A race, a setting, a log and a data file mean the same on both. A deliberate difference is listed in `docs/PENGVIN.md`.
2. **Code is shared unless it cannot be.** Try standard C++17 first. Native code is for what only the system or the host can do.
3. **Windows does not pay for Linux.** No new dependency, launcher requirement or change of behaviour there for the port's sake.
4. **The game is left as it was found.** Never patch bytes that are not the expected ones, and put the original ones back on the way out.

## Where things go

- `src/core`: the driving. Portable, no system or game access at all.
- `src/probe`: everything that touches the game, the disk or the screen.
- `src/third_party/pengvin/pengvin_mod.h`: a copy from PengVIn. Replace it as a whole, never edit it.

Native code is chosen by file name in `src/CMakeLists.txt`, not by `#ifdef`. Shared sources are listed in `src/sources.cmake`.

| Interface | Shared | `*_win32.cpp` and `*_pengvin.cpp` |
|---|---|---|
| `race_ai/probe/platform.hpp` | clocks, file helpers, atomics | guarded memory, durable files, data folder, finding the game |
| `code_patch.hpp` | `jump_patch.cpp` and both hooks on top of it | near memory, exchanging code while threads are paused |
| `ingame_menu.hpp` | `ingame_menu.cpp`, `menu_view.cpp` | window or overlay, keys, mouse |
| `max_sound.hpp` | finding the file, the thread | decoding and playing |
| `plugin.hpp` | `plugin.cpp` | the entry points |

## Conventions

- **No platform `#ifdef` in shared files.** The exceptions are the intrinsics header and `RACE_AI_WIN64_ABI` in `platform.hpp`, and `gmtime` in `platform.cpp`. If you want another one, extend an interface above instead.
- **No `windows.h` or `pengvin_mod.h` in shared headers.** Include them in native files only.
- **A new native function gets both versions in the same change,** with its contract written at the declaration.
- **Paths are `std::filesystem::path`,** joined with `/` and narrow literals. No `std::wstring` or `L"\\"` outside `*_win32.cpp`. File names are case-sensitive on Linux.
- **Game memory goes through `platform::`.** Never follow a pointer of the game directly in new code, and no `__try` outside `platform_win32.cpp`.
- **Functions the game enters through generated code** are marked `RACE_AI_WIN64_ABI`. The gateways are Win64 code on both systems: keep the 32 bytes of shadow space and the 16-byte stack alignment.
- **Hook callbacks run on the game's threads.** They do not allocate, block, write files or throw.
- **PengVIn callbacks** never throw into the host. `pengvin_mod_entry` checks `host->size` once, so later code does not test single functions for null. If you use a newer part of the ABI, raise that check and `abi` in `package/pengvin/mod.toml` together.
- **Text for PengVIn** goes through `pengvin::Utf8()`. `PENGVIN_UTF8_LIT` on a `const char*` silently cuts the text to 7 bytes.
- **File formats** (`*.bin`, `*.json`, `probe.log`) are the same on both systems.
- **Line endings:** some files in `src/probe` have CRLF, and Git keeps them byte for byte. Leave them as they are.
- **Comments** say why, in plain and short sentences. Match the file around them.

## Build and check

```sh
# Linux
cmake -S src -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
python3 tools/pack_pengvin.py build/race_ai.so
```

```bat
rem Windows
cmake -S src -B build -A x64
cmake --build build --config Release --parallel
python tools/pack.py build/Release/race_ai.dll
```

There are no automated tests. CI builds and packs both, and checks that `race_ai.so` exports nothing but `pengvin_mod_entry`. Before calling a change done:

- Both builds pass. If you could only build one, say so.
- A change to hooks, memory access or the menu was tried in the game on each system it touches, or you say that it was not.
- Changes a player notices are in `CHANGELOG.md`.

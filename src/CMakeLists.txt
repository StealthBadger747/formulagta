cmake_minimum_required(VERSION 3.20)

# The one place that holds the version. CMake takes digits only, so the rest stands in the label.
project(formula_gta VERSION 1.0.0 LANGUAGES CXX)
set(FORMULA_GTA_LABEL "-rc.1")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

include(sources.cmake)
# What each system does its own way; see AGENTS.md.
if(WIN32)
  list(APPEND race_ai_probe_core_sources probe/src/platform_win32.cpp)
  list(APPEND race_ai_probe_sources
    probe/src/code_patch_win32.cpp
    probe/src/dll_entry.cpp
    probe/src/ingame_menu_win32.cpp
    probe/src/interpreter_tap.cpp
    probe/src/max_sound_win32.cpp
    probe/src/script_watch_win32.cpp)
else()
  list(APPEND race_ai_probe_core_sources probe/src/platform_pengvin.cpp)
  list(APPEND race_ai_probe_sources
    probe/src/code_patch_pengvin.cpp
    probe/src/ingame_menu_pengvin.cpp
    probe/src/max_sound_pengvin.cpp
    probe/src/pengvin_entry.cpp
    probe/src/script_watch_pengvin.cpp)
endif()

function(race_ai_platform_options target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /permissive-)
  elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${target} PRIVATE -Wall -Wextra
      -fvisibility=hidden -fvisibility-inlines-hidden)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
      target_compile_options(${target} PRIVATE -fno-gnu-unique)
    endif()
  endif()
endfunction()

add_library(race_ai_core STATIC ${race_ai_core_sources})
target_include_directories(race_ai_core PUBLIC core/include)
race_ai_platform_options(race_ai_core)

add_library(race_ai_probe_core STATIC ${race_ai_probe_core_sources})
target_include_directories(race_ai_probe_core PUBLIC
  probe/include core/include third_party/pengvin)
race_ai_platform_options(race_ai_probe_core)
if(WIN32)
  target_compile_definitions(race_ai_probe_core PUBLIC
    WIN32_LEAN_AND_MEAN NOMINMAX _CRT_SECURE_NO_WARNINGS)
endif()

add_library(race_ai SHARED ${race_ai_probe_sources})
target_include_directories(race_ai PRIVATE probe/src)
target_compile_definitions(race_ai PRIVATE
  RACE_AI_PROBE_VERSION="${PROJECT_VERSION}${FORMULA_GTA_LABEL}")
if(WIN32)
  target_link_libraries(race_ai PRIVATE
    race_ai_probe_core race_ai_core psapi gdiplus gdi32 user32 winmm ole32 mfuuid)
  target_compile_options(race_ai PRIVATE /W4 /permissive- /EHsc)
else()
  find_package(Threads REQUIRED)
  target_link_libraries(race_ai PRIVATE
    race_ai_probe_core race_ai_core Threads::Threads)
  target_link_options(race_ai PRIVATE
    -Wl,-z,defs -Wl,-z,now -Wl,-z,relro
    "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/pengvin_exports.map")
  set_target_properties(race_ai PROPERTIES
    PREFIX "" OUTPUT_NAME "race_ai"
    CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
  race_ai_platform_options(race_ai)
endif()

option(FORMULA_GTA_TESTS "Build the tests, which need no game" OFF)
if(FORMULA_GTA_TESTS AND NOT WIN32)
  enable_testing()
  add_subdirectory(tests)
endif()

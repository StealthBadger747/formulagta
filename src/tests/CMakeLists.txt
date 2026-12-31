# With a stand-in for PengVIn and for the game's code; see AGENTS.md.
add_executable(hooks_test
  hooks_test.cpp
  ../probe/src/code_patch_pengvin.cpp
  ../probe/src/inline_detour.cpp
  ../probe/src/interpreter_tap.cpp
  ../probe/src/jump_patch.cpp
  ../probe/src/script_watch_pengvin.cpp)
target_include_directories(hooks_test PRIVATE ../probe/src)
target_link_libraries(hooks_test PRIVATE race_ai_probe_core Threads::Threads)
race_ai_platform_options(hooks_test)
add_test(NAME hooks COMMAND hooks_test)

add_executable(load_test load_test.cpp)
target_include_directories(load_test PRIVATE ../third_party/pengvin)
target_link_libraries(load_test PRIVATE ${CMAKE_DL_LIBS})
add_dependencies(load_test race_ai)
add_test(NAME load COMMAND load_test $<TARGET_FILE:race_ai>)

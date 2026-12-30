#pragma once

#include <cstddef>
#include <cstdint>

// The few things about changing the running game's code that each system does
// its own way: code_patch_win32.cpp and code_patch_pengvin.cpp. What is changed
// and why is in jump_patch.cpp, the same for both. Problems are fixed texts,
// since nothing may ask for memory while the game's threads stand still.
namespace race_ai::probe::code_patch {

inline constexpr std::size_t kBlockBytes = 0x1000;
inline constexpr std::size_t kLongestPatch = 32;

// kBlockBytes of memory that a 5-byte jump at the target can reach.
void* AllocateNear(std::uint64_t target, const char** problem);
// Puts code into such a block and makes it executable and no longer writable.
bool Fill(void* block, const std::uint8_t* code, std::size_t bytes,
          const char** problem);
// Only once nothing can run in the block any more.
void Free(void* block);

// Exchanges code of the game while no other thread runs and none stands in
// these bytes. Changes nothing if they are not the expected ones.
bool Exchange(std::uint64_t site, const std::uint8_t* expected,
              const std::uint8_t* replacement, std::size_t bytes,
              const char** problem);

}  // namespace race_ai::probe::code_patch

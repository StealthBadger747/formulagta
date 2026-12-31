#include "code_patch.hpp"
#include "thread_pause.hpp"

#include <windows.h>
#include <intrin.h>

#include <cstdlib>
#include <cstring>

namespace race_ai::probe::code_patch {
namespace {

bool WriteProtected(std::uint64_t address, const std::uint8_t* bytes,
                    std::size_t length, const char** problem) {
  DWORD old_protect = 0;
  if (VirtualProtect(reinterpret_cast<void*>(address), length,
                     PAGE_EXECUTE_READWRITE, &old_protect) == FALSE) {
    *problem = "VirtualProtect(PAGE_EXECUTE_READWRITE) failed";
    return false;
  }
  // A 16-byte compare-exchange commits the first sixteen bytes as one
  // operation. The remaining bytes are never executed after the jump lands.
  if (length >= 16 && address % 16 == 0) {
    std::uint64_t replacement_lo = 0;
    std::uint64_t replacement_hi = 0;
    std::memcpy(&replacement_lo, bytes, 8);
    std::memcpy(&replacement_hi, bytes + 8, 8);
    bool exchanged = false;
    auto* destination = reinterpret_cast<volatile __int64*>(address);
    for (unsigned attempt = 0; attempt < 16 && !exchanged; ++attempt) {
      alignas(16) __int64 comparison[2] = {
          _InterlockedCompareExchange64(destination, 0, 0),
          _InterlockedCompareExchange64(destination + 1, 0, 0)};
      exchanged = _InterlockedCompareExchange128(
                      destination, static_cast<__int64>(replacement_hi),
                      static_cast<__int64>(replacement_lo), comparison) != 0;
    }
    if (!exchanged) {
      DWORD ignored = 0;
      VirtualProtect(reinterpret_cast<void*>(address), length, old_protect,
                     &ignored);
      *problem = "hook bytes changed concurrently";
      return false;
    }
    std::memcpy(reinterpret_cast<void*>(address + 16), bytes + 16, length - 16);
  } else {
    std::memcpy(reinterpret_cast<void*>(address), bytes, length);
  }
  FlushInstructionCache(GetCurrentProcess(), reinterpret_cast<void*>(address),
                        length);
  DWORD ignored = 0;
  if (VirtualProtect(reinterpret_cast<void*>(address), length, old_protect,
                     &ignored) == FALSE) {
    *problem = "VirtualProtect could not restore page protection";
    return false;
  }
  return true;
}

}  // namespace

void* AllocateNear(std::uint64_t target, const char** problem) {
  constexpr std::uint64_t kStep = 0x10000;
  constexpr std::uint64_t kMaxDistance = 0x70000000;
  const std::uint64_t origin = target & ~(kStep - 1);
  for (std::uint64_t distance = kStep; distance < kMaxDistance;
       distance += kStep) {
    for (const std::uint64_t candidate :
         {origin + distance, origin - distance}) {
      if (candidate < kStep ||
          std::llabs(static_cast<long long>(candidate - target)) >= INT32_MAX) {
        continue;
      }
      void* memory =
          VirtualAlloc(reinterpret_cast<void*>(candidate), kBlockBytes,
                       MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
      if (memory != nullptr) return memory;
    }
  }
  *problem = "no memory within +/-2 GiB of the hook site";
  return nullptr;
}

bool Fill(void* block, const std::uint8_t* code, std::size_t bytes,
          const char** problem) {
  std::memcpy(block, code, bytes);
  DWORD old_protect = 0;
  if (VirtualProtect(block, kBlockBytes, PAGE_EXECUTE_READ, &old_protect) ==
      FALSE) {
    *problem = "gateway VirtualProtect failed";
    return false;
  }
  FlushInstructionCache(GetCurrentProcess(), block, bytes);
  return true;
}

void Free(void* block) { VirtualFree(block, 0, MEM_RELEASE); }

bool Exchange(std::uint64_t site, const std::uint8_t* expected,
              const std::uint8_t* replacement, std::size_t bytes,
              const char** problem) {
  ThreadPause others;
  if (!others.Stop(site, bytes, problem)) return false;
  if (std::memcmp(reinterpret_cast<const void*>(site), expected, bytes) != 0) {
    *problem = "the bytes to be replaced are not the expected ones";
    return false;
  }
  return WriteProtected(site, replacement, bytes, problem);
}

}  // namespace race_ai::probe::code_patch

#include "code_patch.hpp"
#include "pengvin_host.hpp"
#include "race_ai/probe/platform.hpp"

#include <cstring>

namespace race_ai::probe::code_patch {
namespace {

// PengVIn takes the values of VirtualProtect.
constexpr std::uint32_t kReadWrite = 0x04;
constexpr std::uint32_t kExecuteRead = 0x20;
// While the game starts, its threads can be busy for longer than one call tries.
// Each hook is only installed once, so giving up early loses it for the whole
// session. The game runs on between the calls.
constexpr std::uint32_t kTries = 10;
constexpr std::uint64_t kBusyMs = 3000;
constexpr std::uint32_t kPauseMs = 20;

const pengvin_code_api_t& Code() { return pengvin::Host()->code; }

}  // namespace

void* AllocateNear(std::uint64_t /*target*/, const char** problem) {
  // Within reach of every byte of the game's image.
  const std::uintptr_t block =
      Code().near_alloc(Code().ctx, kBlockBytes, kReadWrite);
  if (block == 0) *problem = "no memory within +/-2 GiB of the hook site";
  return reinterpret_cast<void*>(block);
}

bool Fill(void* block, const std::uint8_t* code, std::size_t bytes,
          const char** problem) {
  std::memcpy(block, code, bytes);
  if (!Code().near_protect(Code().ctx, reinterpret_cast<std::uintptr_t>(block),
                           kBlockBytes, kExecuteRead)) {
    *problem = "gateway near_protect failed";
    return false;
  }
  return true;
}

void Free(void* block) {
  Code().near_free(Code().ctx, reinterpret_cast<std::uintptr_t>(block));
}

bool Exchange(std::uint64_t site, const std::uint8_t* expected,
              const std::uint8_t* replacement, std::size_t bytes,
              const char** problem) {
  pengvin_code_patch_t patch{};
  patch.size = sizeof(patch);
  patch.len = static_cast<std::uint32_t>(bytes);
  patch.addr = site;
  patch.expected = expected;
  patch.bytes = replacement;
  const std::uint64_t give_up = platform::NowMs() + kBusyMs;
  std::uint32_t result = Code().patch_paused(Code().ctx, &patch, 1, kTries);
  while (result == PENGVIN_CODE_BUSY && platform::NowMs() < give_up) {
    platform::SleepMs(kPauseMs);
    result = Code().patch_paused(Code().ctx, &patch, 1, kTries);
  }
  switch (result) {
    case PENGVIN_CODE_OK:
      return true;
    case PENGVIN_CODE_MISMATCH:
      *problem = "the bytes to be replaced are not the expected ones";
      return false;
    case PENGVIN_CODE_BUSY:
      *problem = "a thread is executing inside the bytes to be replaced";
      return false;
    case PENGVIN_CODE_FAILED:
      *problem = "the page protection could not be changed";
      return false;
    default:
      *problem = "PengVIn refused the patch";
      return false;
  }
}

}  // namespace race_ai::probe::code_patch

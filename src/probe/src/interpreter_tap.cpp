#include "interpreter_tap.hpp"

#if RACE_AI_WINDOWS
#include "thread_pause.hpp"
#else
#include <pengvin_mod.h>
#endif

#include <array>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <vector>

namespace race_ai::probe {
namespace {

constexpr std::size_t kGatewaySize = 0x1000;
constexpr std::size_t kPatchOffset = 8;
constexpr std::size_t kPatchSize = 5;
constexpr std::uint32_t kPageExecuteRead = 0x20;
constexpr std::uint32_t kPageExecuteReadWrite = 0x40;

std::uint64_t AddressOf(const void* pointer) {
  return reinterpret_cast<std::uint64_t>(pointer);
}

template <typename Function>
std::uint64_t FunctionAddress(Function function) noexcept {
  static_assert(sizeof(function) == sizeof(std::uint64_t));
  std::uint64_t value = 0;
  std::memcpy(&value, &function, sizeof(value));
  return value;
}

void Append(std::vector<std::uint8_t>* code, std::initializer_list<std::uint8_t> bytes) {
  code->insert(code->end(), bytes.begin(), bytes.end());
}

void AppendU64(std::vector<std::uint8_t>* code, std::uint64_t value) {
  for (unsigned shift = 0; shift < 64; shift += 8) {
    code->push_back(static_cast<std::uint8_t>(value >> shift));
  }
}

#if RACE_AI_WINDOWS
void* AllocateGatewayNear(std::uint64_t target, std::wstring* error) {
  constexpr std::uint64_t kStep = 0x10000;
  constexpr std::uint64_t kMaxDistance = 0x70000000;
  const std::uint64_t origin = target & ~(kStep - 1);
  for (std::uint64_t distance = kStep; distance < kMaxDistance; distance += kStep) {
    const std::uint64_t candidates[2] = {origin + distance, origin - distance};
    for (std::uint64_t candidate : candidates) {
      if (candidate < kStep ||
          std::llabs(static_cast<long long>(candidate - target)) >= INT32_MAX) {
        continue;
      }
      void* memory = VirtualAlloc(reinterpret_cast<void*>(candidate), kGatewaySize,
                                  MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
      if (memory != nullptr) {
        return memory;
      }
    }
  }
  *error = L"no executable allocation within +/-2 GiB of the interpreter tap";
  return nullptr;
}

bool WriteCode(std::uint64_t address, const std::uint8_t* bytes, std::size_t length,
               const char** error) {
  DWORD old_protect = 0;
  if (VirtualProtect(reinterpret_cast<void*>(address), length,
                     PAGE_EXECUTE_READWRITE, &old_protect) == FALSE) {
    *error = "VirtualProtect(PAGE_EXECUTE_READWRITE) failed";
    return false;
  }
  // Every other process thread is suspended by the caller.
  std::memcpy(reinterpret_cast<void*>(address), bytes, length);
  FlushInstructionCache(GetCurrentProcess(), reinterpret_cast<void*>(address), length);
  DWORD ignored = 0;
  if (VirtualProtect(reinterpret_cast<void*>(address), length, old_protect,
                     &ignored) == FALSE) {
    *error = "VirtualProtect could not restore page protection";
    return false;
  }
  return true;
}
#endif

std::vector<std::uint8_t> MakeGateway(std::uint64_t site,
                                      const std::uint8_t* original,
                                      std::size_t original_size,
                                      std::uint64_t callback) {
  std::vector<std::uint8_t> code;
  code.reserve(256);
  // Replay lea rcx,[rsp+a8]; vzeroupper; call r15. The real handler writes its
  // result before the integer-only observer runs.
  code.insert(code.end(), original, original + original_size);
  code.push_back(0x9c);
  const std::uint8_t first_pushes[] = {0x50, 0x51, 0x52, 0x53, 0x55, 0x56, 0x57};
  code.insert(code.end(), std::begin(first_pushes), std::end(first_pushes));
  for (std::uint8_t low = 0x50; low <= 0x57; ++low) {
    code.push_back(0x41);
    code.push_back(low);
  }
  // 16 pushes preserve alignment; reserve the Win64 shadow space for the
  // ms_abi callback. The saved r15 is at rsp+0x20 and old RSP+0xa8 at rsp+0x148.
  Append(&code, {0x48, 0x83, 0xec, 0x20});  // sub rsp, 0x20
  Append(&code, {0x48, 0x8b, 0x54, 0x24, 0x20});  // mov rdx, [rsp+0x20]
  Append(&code, {0x48, 0x8d, 0x8c, 0x24, 0x48, 0x01, 0x00, 0x00});
  Append(&code, {0x48, 0xb8});
  AppendU64(&code, callback);
  Append(&code, {0xff, 0xd0});
  Append(&code, {0x48, 0x83, 0xc4, 0x20});  // add rsp, 0x20
  for (int low = 0x5f; low >= 0x58; --low) {
    code.push_back(0x41);
    code.push_back(static_cast<std::uint8_t>(low));
  }
  const std::uint8_t restores[] = {0x5f, 0x5e, 0x5d, 0x5b, 0x5a, 0x59, 0x58, 0x9d};
  code.insert(code.end(), std::begin(restores), std::end(restores));
  Append(&code, {0xff, 0x25, 0x00, 0x00, 0x00, 0x00});
  AppendU64(&code, site + original_size);
  return code;
}

}  // namespace

InterpreterTap::~InterpreterTap() {
  std::string ignored;
  if (installed()) {
    Restore(&ignored);
  }
}

void RACE_AI_CDECL InterpreterTap::Dispatch(void* call_context,
                                            void* handler) noexcept {
  InterpreterTap* self = current_.load(std::memory_order_acquire);
  if (self == nullptr) {
    return;
  }
  self->in_flight_.fetch_add(1, std::memory_order_acquire);
  if (self->active_.load(std::memory_order_acquire) && self->callback_ != nullptr) {
    self->callback_(call_context, handler);
  }
  self->in_flight_.fetch_sub(1, std::memory_order_release);
}

bool InterpreterTap::Install(std::uint64_t interpreter_site,
                             const std::uint8_t* expected_site_bytes,
                             std::size_t expected_size, Callback callback,
                             std::string* error) {
  if (installed() || expected_site_bytes == nullptr || callback == nullptr ||
      expected_size < kPatchOffset + kPatchSize || expected_size > sizeof(expected_)) {
    *error = "invalid interpreter tap request";
    return false;
  }
#if RACE_AI_WINDOWS
  auto* site = reinterpret_cast<std::uint8_t*>(interpreter_site);
  if (std::memcmp(site, expected_site_bytes, expected_size) != 0) {
    *error = "expected interpreter bytes do not match the live image";
    return false;
  }
  std::wstring wide_error;
  gateway_ = AllocateGatewayNear(interpreter_site, &wide_error);
  if (gateway_ == nullptr) {
    error->assign(wide_error.begin(), wide_error.end());
    return false;
  }
  const std::vector<std::uint8_t> gateway = MakeGateway(
      interpreter_site, expected_site_bytes, expected_size,
      FunctionAddress(&InterpreterTap::Dispatch));
  if (gateway.size() > kGatewaySize ||
      std::llabs(static_cast<long long>(AddressOf(gateway_) - interpreter_site)) >= INT32_MAX) {
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    *error = "interpreter gateway construction failed";
    return false;
  }
  std::memcpy(gateway_, gateway.data(), gateway.size());
  DWORD old_gateway_protect = 0;
  if (VirtualProtect(gateway_, kGatewaySize, PAGE_EXECUTE_READ,
                     &old_gateway_protect) == FALSE) {
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    *error = "interpreter gateway VirtualProtect failed";
    return false;
  }
  FlushInstructionCache(GetCurrentProcess(), gateway_, gateway.size());
  site_ = site;
  callback_ = callback;
  current_.store(this, std::memory_order_release);
  expected_size_ = expected_size;
  std::memcpy(expected_, expected_site_bytes, expected_size);

  ThreadPause others;
  const char* problem = "";
  if (!others.Stop(interpreter_site, expected_size, &problem)) {
    *error = problem;
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    return false;
  }
  std::uint8_t replacement[kPatchSize] = {};
  replacement[0] = 0xe9;
  const std::uint64_t patch_site = interpreter_site + kPatchOffset;
  const std::int32_t relative =
      static_cast<std::int32_t>(AddressOf(gateway_) - (patch_site + 5));
  std::memcpy(replacement + 1, &relative, sizeof(relative));
  active_.store(true, std::memory_order_release);
  const bool written =
      WriteCode(patch_site, replacement, sizeof(replacement), &problem);
  if (!written) active_.store(false, std::memory_order_release);
  others.Resume();
  if (!written) {
    *error = problem;
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    return false;
  }
  installed_.store(true, std::memory_order_release);
  return true;
#else
  auto* site = reinterpret_cast<std::uint8_t*>(interpreter_site);
  const pengvin_host_api_t* host = platform::Host();
  const pengvin_code_api_t* code = platform::Code();
  if (host == nullptr || code == nullptr || code->near_alloc == nullptr ||
      code->near_protect == nullptr || code->near_free == nullptr ||
      code->patch_paused == nullptr) {
    *error = "PengVIn ABI 1.6 code API is unavailable";
    return false;
  }
  std::array<std::uint8_t, 32> live{};
  if (!platform::CopyProcess(interpreter_site, live.data(), expected_size)) {
    *error = "cannot read the interpreter hook site";
    return false;
  }
  if (std::memcmp(live.data(), expected_site_bytes, expected_size) != 0) {
    *error = "expected interpreter bytes do not match the live image";
    return false;
  }
  const std::uintptr_t block = code->near_alloc(code->ctx, kGatewaySize,
                                                kPageExecuteReadWrite);
  if (block == 0) {
    *error = "no executable allocation within +/-2 GiB of the interpreter tap";
    return false;
  }
  gateway_ = reinterpret_cast<void*>(block);
  const std::vector<std::uint8_t> gateway = MakeGateway(
      interpreter_site, expected_site_bytes, expected_size,
      FunctionAddress(&InterpreterTap::Dispatch));
  const std::uint64_t patch_site = interpreter_site + kPatchOffset;
  if (gateway.size() > kGatewaySize ||
      std::llabs(static_cast<long long>(block - (patch_site + 5))) >= INT32_MAX) {
    code->near_free(code->ctx, block);
    gateway_ = nullptr;
    *error = "interpreter gateway construction failed";
    return false;
  }
  std::memcpy(gateway_, gateway.data(), gateway.size());
  if (!code->near_protect(code->ctx, block, kGatewaySize, kPageExecuteRead)) {
    code->near_free(code->ctx, block);
    gateway_ = nullptr;
    *error = "interpreter gateway near_protect failed";
    return false;
  }
  site_ = site;
  callback_ = callback;
  current_.store(this, std::memory_order_release);
  expected_size_ = expected_size;
  std::memcpy(expected_, expected_site_bytes, expected_size);

  std::uint8_t replacement[kPatchSize] = {};
  replacement[0] = 0xe9;
  const std::int32_t relative =
      static_cast<std::int32_t>(block - (patch_site + 5));
  std::memcpy(replacement + 1, &relative, sizeof(relative));
  pengvin_code_patch_t patch{};
  patch.size = static_cast<std::uint32_t>(sizeof(patch));
  patch.len = static_cast<std::uint32_t>(kPatchSize);
  patch.addr = static_cast<std::uintptr_t>(patch_site);
  patch.expected = expected_ + kPatchOffset;
  patch.bytes = replacement;
  patch.out_previous = nullptr;
  active_.store(true, std::memory_order_release);
  const std::uint32_t result = code->patch_paused(code->ctx, &patch, 1, 50);
  if (result != PENGVIN_CODE_OK) {
    active_.store(false, std::memory_order_release);
    current_.store(nullptr, std::memory_order_release);
    site_ = nullptr;
    callback_ = nullptr;
    code->near_free(code->ctx, block);
    gateway_ = nullptr;
    *error = "patch_paused refused the interpreter hook site (code=" +
             std::to_string(result) + ")";
    return false;
  }
  installed_.store(true, std::memory_order_release);
  return true;
#endif
}

bool InterpreterTap::Restore(std::string* error) {
  if (!installed() || site_ == nullptr) {
    *error = "interpreter tap is not installed";
    return false;
  }
  active_.store(false, std::memory_order_release);
  const std::uint64_t patch_site = AddressOf(site_) + kPatchOffset;
#if RACE_AI_WINDOWS
  const auto* bytes = reinterpret_cast<const std::uint8_t*>(patch_site);
  if (bytes[0] != 0xe9) {
    *error = "interpreter tap site no longer contains our jump; left untouched";
    return false;
  }
  std::int32_t relative = 0;
  std::memcpy(&relative, bytes + 1, sizeof(relative));
  if (patch_site + 5 + static_cast<std::int64_t>(relative) != AddressOf(gateway_)) {
    *error = "interpreter tap site belongs to another detour; left untouched";
    return false;
  }
  ThreadPause others;
  const char* problem = "";
  const bool taken_out =
      others.Stop(AddressOf(site_), expected_size_, &problem) &&
      WriteCode(patch_site, expected_ + kPatchOffset, kPatchSize, &problem);
  others.Resume();
  if (!taken_out) {
    *error = problem;
    return false;
  }
  installed_.store(false, std::memory_order_release);
  // Whoever is still in the gateway gets the time to leave it.
  platform::SleepMs(250);
  for (unsigned attempt = 0; attempt < 1000 && in_flight() != 0; ++attempt) {
    platform::SleepMs(1);
  }
  if (in_flight() == 0) {
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
  }
  current_.store(nullptr, std::memory_order_release);
  site_ = nullptr;
  return true;
#else
  const pengvin_host_api_t* host = platform::Host();
  const pengvin_code_api_t* code = platform::Code();
  if (host == nullptr || code == nullptr || code->patch_paused == nullptr ||
      code->near_free == nullptr) {
    *error = "PengVIn ABI 1.6 code API is unavailable";
    return false;
  }
  std::uint8_t current[kPatchSize] = {};
  if (!platform::CopyProcess(patch_site, current, sizeof(current))) {
    *error = "cannot read the interpreter hook site";
    return false;
  }
  if (current[0] != 0xe9) {
    *error = "interpreter tap site no longer contains our jump; left untouched";
    return false;
  }
  std::int32_t relative = 0;
  std::memcpy(&relative, current + 1, sizeof(relative));
  if (patch_site + 5 + static_cast<std::int64_t>(relative) != AddressOf(gateway_)) {
    *error = "interpreter tap site belongs to another detour; left untouched";
    return false;
  }
  pengvin_code_patch_t patch{};
  patch.size = static_cast<std::uint32_t>(sizeof(patch));
  patch.len = static_cast<std::uint32_t>(kPatchSize);
  patch.addr = static_cast<std::uintptr_t>(patch_site);
  patch.expected = current;
  patch.bytes = expected_ + kPatchOffset;
  patch.out_previous = nullptr;
  const std::uint32_t result = code->patch_paused(code->ctx, &patch, 1, 50);
  if (result != PENGVIN_CODE_OK) {
    *error = "patch_paused refused to restore the interpreter hook site (code=" +
             std::to_string(result) + ")";
    return false;
  }
  installed_.store(false, std::memory_order_release);
  // Whoever is still in the gateway gets the time to leave it.
  platform::SleepMs(250);
  for (unsigned attempt = 0; attempt < 1000 && in_flight() != 0; ++attempt) {
    platform::SleepMs(1);
  }
  if (in_flight() == 0) {
    code->near_free(code->ctx, reinterpret_cast<std::uintptr_t>(gateway_));
    gateway_ = nullptr;
  }
  current_.store(nullptr, std::memory_order_release);
  site_ = nullptr;
  return true;
#endif
}

}  // namespace race_ai::probe

#include "inline_detour.hpp"

#if RACE_AI_WINDOWS
#include "thread_pause.hpp"
#else
#include <pengvin_mod.h>
#endif

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace race_ai::probe {
namespace {

constexpr std::size_t kGatewaySize = 0x1000;
constexpr std::uint32_t kPageExecuteRead = 0x20;
constexpr std::uint32_t kPageExecuteReadWrite = 0x40;

std::uint64_t AddressOf(const void* p) {
  return reinterpret_cast<std::uint64_t>(p);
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
  *error = L"no executable allocation within +/-2 GiB of the hook site";
  return nullptr;
}

bool WriteProtected(std::uint64_t address, const std::uint8_t* bytes,
                    std::size_t length, const char** error) {
  DWORD old_protect = 0;
  if (VirtualProtect(reinterpret_cast<void*>(address), length,
                     PAGE_EXECUTE_READWRITE, &old_protect) == FALSE) {
    *error = "VirtualProtect(PAGE_EXECUTE_READWRITE) failed";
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
      std::uint64_t comparison_lo = static_cast<std::uint64_t>(
          _InterlockedCompareExchange64(destination, 0, 0));
      std::uint64_t comparison_hi = static_cast<std::uint64_t>(
          _InterlockedCompareExchange64(destination + 1, 0, 0));
      if (_InterlockedCompareExchange128(
              destination, static_cast<__int64>(replacement_hi),
              static_cast<__int64>(replacement_lo),
              reinterpret_cast<__int64*>(&comparison_lo)) != 0) {
        exchanged = true;
      }
    }
    if (!exchanged) {
      DWORD ignored = 0;
      VirtualProtect(reinterpret_cast<void*>(address), length, old_protect, &ignored);
      *error = "hook bytes changed concurrently";
      return false;
    }
    if (length > 16) {
      std::memcpy(reinterpret_cast<void*>(address + 16), bytes + 16, length - 16);
    }
  } else {
    std::memcpy(reinterpret_cast<void*>(address), bytes, length);
  }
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

std::vector<std::uint8_t> MakeGateway(const InlineDetour* owner,
                                      std::uint64_t trampoline, void* site,
                                      std::size_t patch_length,
                                      const std::uint8_t* prologue,
                                      std::size_t prologue_size) {
  std::vector<std::uint8_t> code;
  code.reserve(256 + prologue_size);
  code.push_back(0x9c);  // pushfq
  const std::uint8_t pushes[] = {0x50, 0x51, 0x52, 0x53, 0x55, 0x56, 0x57};
  code.insert(code.end(), std::begin(pushes), std::end(pushes));
  for (std::uint8_t low = 0x50; low <= 0x57; ++low) {
    code.push_back(0x41);
    code.push_back(low);
  }
  Append(&code, {0x48, 0x81, 0xec, 0x88, 0x00, 0x00, 0x00});  // sub rsp, 0x88
  for (std::uint8_t x = 0; x < 6; ++x) {
    Append(&code, {0x66, 0x0f, 0x7f, static_cast<std::uint8_t>(0x44 + (x << 3)),
                   0x24, static_cast<std::uint8_t>(0x20 + x * 16)});
  }
  Append(&code, {0x48, 0xb9});  // movabs rcx, owner
  AppendU64(&code, AddressOf(owner));
  Append(&code, {0x48, 0x8b, 0x94, 0x24, 0xf0, 0x00, 0x00, 0x00});  // original rcx
  Append(&code, {0x4c, 0x8b, 0x84, 0x24, 0xe8, 0x00, 0x00, 0x00});  // original rdx
  Append(&code, {0x49, 0x89, 0xe1});  // r9 = saved-register stack base
  Append(&code, {0x48, 0xb8});  // movabs rax, Gateway
  AppendU64(&code, trampoline);
  Append(&code, {0xff, 0xd0});  // call rax
  Append(&code, {0x84, 0xc0});  // test al, al: true replays the original
  const std::size_t bypass_branch = code.size();
  Append(&code, {0x0f, 0x84, 0x00, 0x00, 0x00, 0x00});  // jz bypass
  const auto append_restore = [&code]() {
    for (std::uint8_t x = 0; x < 6; ++x) {
      Append(&code, {0x66, 0x0f, 0x6f,
                     static_cast<std::uint8_t>(0x44 + (x << 3)), 0x24,
                     static_cast<std::uint8_t>(0x20 + x * 16)});
    }
    Append(&code, {0x48, 0x81, 0xc4, 0x88, 0x00, 0x00, 0x00});  // add rsp, 0x88
    for (int low = 0x5f; low >= 0x58; --low) {
      code.push_back(0x41);
      code.push_back(static_cast<std::uint8_t>(low));
    }
    const std::uint8_t pops[] = {0x5f, 0x5e, 0x5d, 0x5b, 0x5a, 0x59, 0x58, 0x9d};
    code.insert(code.end(), std::begin(pops), std::end(pops));
  };
  append_restore();
  code.insert(code.end(), prologue, prologue + prologue_size);
  const std::uint64_t resume = AddressOf(site) + patch_length;
  Append(&code, {0xff, 0x25, 0x00, 0x00, 0x00, 0x00});
  AppendU64(&code, resume);
  const std::size_t bypass_target = code.size();
  const std::int32_t bypass_relative = static_cast<std::int32_t>(
      bypass_target - (bypass_branch + 6));
  std::memcpy(code.data() + bypass_branch + 2, &bypass_relative,
              sizeof(bypass_relative));
  append_restore();
  code.push_back(0xc3);  // return to the original caller without replaying
  return code;
}

}  // namespace

InlineDetour::~InlineDetour() {
  std::string ignored;
  if (installed()) {
    Restore(&ignored);
  }
}

bool RACE_AI_CDECL InlineDetour::Gateway(void* self, void* original_arg0,
                                         void* original_arg1,
                                         const void* capture_base) noexcept {
  auto* detour = static_cast<InlineDetour*>(self);
  detour->in_flight_.fetch_add(1, std::memory_order_acquire);
  bool replay_original = true;
  if (detour->active_.load(std::memory_order_acquire) && detour->callback_ != nullptr) {
    detour->callback_(detour->site_, original_arg0, original_arg1);
    if (detour->floating_callback_ != nullptr) {
      const auto* base = static_cast<const std::uint8_t*>(capture_base);
      const auto read_u64 = [base](std::size_t offset) noexcept {
        std::uint64_t value = 0;
        std::memcpy(&value, base + offset, sizeof(value));
        return value;
      };
      OriginalEntryState state;
      state.rax = read_u64(0xf8);
      state.rcx = read_u64(0xf0);
      state.rdx = read_u64(0xe8);
      state.rbx = read_u64(0xe0);
      state.rbp = read_u64(0xd8);
      state.rsi = read_u64(0xd0);
      state.rdi = read_u64(0xc8);
      state.r8 = read_u64(0xc0);
      state.r9 = read_u64(0xb8);
      state.r10 = read_u64(0xb0);
      state.r11 = read_u64(0xa8);
      state.r12 = read_u64(0xa0);
      state.r13 = read_u64(0x98);
      state.r14 = read_u64(0x90);
      state.r15 = read_u64(0x88);
      state.return_address = read_u64(0x108);
      state.rsp = AddressOf(base) + 0x110;
      const float* original_xmm =
          reinterpret_cast<const float*>(base + 0x20);
      detour->floating_callback_(detour->site_, original_arg0, original_arg1,
                                  original_xmm, &state);
    }
    replay_original = !detour->bypass_original_.load(std::memory_order_acquire);
  }
  detour->in_flight_.fetch_sub(1, std::memory_order_release);
  return replay_original;
}

bool InlineDetour::Install(void* site, const std::uint8_t* expected,
                           std::size_t expected_size, std::size_t patch_size,
                           Callback callback, std::string* error) {
  return Install(site, expected, expected_size, patch_size, callback, nullptr,
                 error);
}

bool InlineDetour::Install(void* site, const std::uint8_t* expected,
                           std::size_t expected_size, std::size_t patch_size,
                           Callback callback, FloatingCallback floating_callback,
                           std::string* error) {
  if (installed() || site == nullptr || expected == nullptr || callback == nullptr ||
      patch_size < 5 || expected_size < patch_size || expected_size > sizeof(expected_)) {
    *error = "invalid detour request";
    return false;
  }
  bypass_original_.store(false, std::memory_order_release);
  const std::uint64_t site_address = AddressOf(site);
#if RACE_AI_WINDOWS
  if (site_address % 16 != 0) {
    *error = "hook site must be 16-byte aligned for an atomic prologue commit";
    return false;
  }
  if (std::memcmp(site, expected, expected_size) != 0) {
    *error = "expected prologue bytes do not match the live image";
    return false;
  }
  std::wstring wide_error;
  gateway_ = AllocateGatewayNear(site_address, &wide_error);
  if (gateway_ == nullptr) {
    error->assign(wide_error.begin(), wide_error.end());
    return false;
  }
  const std::vector<std::uint8_t> gateway = MakeGateway(
      this, FunctionAddress(&InlineDetour::Gateway), site, patch_size,
      expected, patch_size);
  if (gateway.size() > kGatewaySize ||
      std::llabs(static_cast<long long>(AddressOf(gateway_) - site_address)) >= INT32_MAX) {
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    *error = "gateway construction failed";
    return false;
  }
  std::memcpy(gateway_, gateway.data(), gateway.size());
  DWORD old_gateway_protect = 0;
  if (VirtualProtect(gateway_, kGatewaySize, PAGE_EXECUTE_READ,
                     &old_gateway_protect) == FALSE) {
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    *error = "gateway VirtualProtect failed";
    return false;
  }
  FlushInstructionCache(GetCurrentProcess(), gateway_, gateway.size());

  site_ = site;
  callback_ = callback;
  floating_callback_ = floating_callback;
  expected_size_ = expected_size;
  patch_size_ = patch_size;
  std::memcpy(expected_, expected, expected_size);

  ThreadPause others;
  const char* problem = "";
  if (!others.Stop(site_address, patch_size, &problem)) {
    *error = problem;
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    return false;
  }
  std::array<std::uint8_t, 32> replacement{};
  replacement.fill(0xcc);
  replacement[0] = 0xe9;
  const std::int32_t relative = static_cast<std::int32_t>(
      AddressOf(gateway_) - (site_address + 5));
  std::memcpy(replacement.data() + 1, &relative, sizeof(relative));
  active_.store(true, std::memory_order_release);
  const bool written = WriteProtected(site_address, replacement.data(),
                                      patch_size, &problem);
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
  const pengvin_host_api_t* host = platform::Host();
  const pengvin_code_api_t* code = platform::Code();
  if (host == nullptr || code == nullptr || code->near_alloc == nullptr ||
      code->near_protect == nullptr || code->near_free == nullptr ||
      code->patch_paused == nullptr) {
    *error = "PengVIn ABI 1.6 code API is unavailable";
    return false;
  }
  std::array<std::uint8_t, 32> live{};
  if (expected_size > live.size() ||
      !platform::CopyProcess(site_address, live.data(), expected_size)) {
    *error = "cannot read the hook site";
    return false;
  }
  if (std::memcmp(live.data(), expected, expected_size) != 0) {
    *error = "expected prologue bytes do not match the live image";
    return false;
  }
  const std::uintptr_t block = code->near_alloc(code->ctx, kGatewaySize,
                                                kPageExecuteReadWrite);
  if (block == 0) {
    *error = "no executable allocation within +/-2 GiB of the hook site";
    return false;
  }
  gateway_ = reinterpret_cast<void*>(block);
  const std::vector<std::uint8_t> gateway = MakeGateway(
      this, FunctionAddress(&InlineDetour::Gateway), site, patch_size,
      expected, patch_size);
  if (gateway.size() > kGatewaySize ||
      std::llabs(static_cast<long long>(block - (site_address + 5))) >= INT32_MAX) {
    code->near_free(code->ctx, block);
    gateway_ = nullptr;
    *error = "gateway construction failed";
    return false;
  }
  std::memcpy(gateway_, gateway.data(), gateway.size());
  if (!code->near_protect(code->ctx, block, kGatewaySize,
                          kPageExecuteRead)) {
    code->near_free(code->ctx, block);
    gateway_ = nullptr;
    *error = "gateway near_protect failed";
    return false;
  }

  site_ = site;
  callback_ = callback;
  floating_callback_ = floating_callback;
  expected_size_ = expected_size;
  patch_size_ = patch_size;
  std::memcpy(expected_, expected, expected_size);

  std::array<std::uint8_t, 32> replacement{};
  replacement.fill(0xcc);
  replacement[0] = 0xe9;
  const std::int32_t relative = static_cast<std::int32_t>(
      block - (site_address + 5));
  std::memcpy(replacement.data() + 1, &relative, sizeof(relative));
  pengvin_code_patch_t patch{};
  patch.size = static_cast<std::uint32_t>(sizeof(patch));
  patch.len = static_cast<std::uint32_t>(patch_size);
  patch.addr = static_cast<std::uintptr_t>(site_address);
  patch.expected = expected;
  patch.bytes = replacement.data();
  patch.out_previous = nullptr;
  active_.store(true, std::memory_order_release);
  const std::uint32_t result =
      code->patch_paused(code->ctx, &patch, 1, 50);
  if (result != PENGVIN_CODE_OK) {
    active_.store(false, std::memory_order_release);
    site_ = nullptr;
    callback_ = nullptr;
    floating_callback_ = nullptr;
    code->near_free(code->ctx, block);
    gateway_ = nullptr;
    *error = "patch_paused refused the hook site (code=" +
             std::to_string(result) + ")";
    return false;
  }
  installed_.store(true, std::memory_order_release);
  return true;
#endif
}

bool InlineDetour::Restore(std::string* error) {
  if (!installed()) {
    *error = "detour is not installed";
    return false;
  }
  bypass_original_.store(false, std::memory_order_release);
  active_.store(false, std::memory_order_release);
  const std::uint64_t site_address = AddressOf(site_);
#if RACE_AI_WINDOWS
  const auto* site_bytes = static_cast<const std::uint8_t*>(site_);
  if (site_bytes[0] != 0xe9) {
    *error = "hook site no longer contains our jump; left untouched";
    return false;
  }
  std::int32_t relative = 0;
  std::memcpy(&relative, site_bytes + 1, sizeof(relative));
  if (site_address + 5 + static_cast<std::int64_t>(relative) != AddressOf(gateway_)) {
    *error = "hook site now belongs to another detour; left untouched";
    return false;
  }
  ThreadPause others;
  const char* problem = "";
  const bool taken_out =
      others.Stop(site_address, patch_size_, &problem) &&
      WriteProtected(site_address, expected_, patch_size_, &problem);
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
  site_ = nullptr;
  callback_ = nullptr;
  floating_callback_ = nullptr;
  return true;
#else
  const pengvin_host_api_t* host = platform::Host();
  const pengvin_code_api_t* code = platform::Code();
  if (host == nullptr || code == nullptr || code->patch_paused == nullptr ||
      code->near_free == nullptr) {
    *error = "PengVIn ABI 1.6 code API is unavailable";
    return false;
  }
  std::array<std::uint8_t, 32> replacement{};
  replacement.fill(0xcc);
  replacement[0] = 0xe9;
  const std::int32_t relative = static_cast<std::int32_t>(
      AddressOf(gateway_) - (site_address + 5));
  std::memcpy(replacement.data() + 1, &relative, sizeof(relative));
  std::array<std::uint8_t, 32> current{};
  if (!platform::CopyProcess(site_address, current.data(), patch_size_) ||
      std::memcmp(current.data(), replacement.data(), patch_size_) != 0) {
    *error = "hook site no longer contains our jump; left untouched";
    return false;
  }
  pengvin_code_patch_t patch{};
  patch.size = static_cast<std::uint32_t>(sizeof(patch));
  patch.len = static_cast<std::uint32_t>(patch_size_);
  patch.addr = static_cast<std::uintptr_t>(site_address);
  patch.expected = replacement.data();
  patch.bytes = expected_;
  patch.out_previous = nullptr;
  const std::uint32_t result = code->patch_paused(code->ctx, &patch, 1, 50);
  if (result != PENGVIN_CODE_OK) {
    *error = "patch_paused refused to restore the hook site (code=" +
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
  site_ = nullptr;
  callback_ = nullptr;
  floating_callback_ = nullptr;
  return true;
#endif
}

}  // namespace race_ai::probe

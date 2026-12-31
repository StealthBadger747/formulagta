#include "inline_detour.hpp"

#include "race_ai/probe/platform.hpp"

#include <cstring>
#include <vector>

namespace race_ai::probe {
namespace {

std::uint64_t AddressOf(const void* p) {
  return reinterpret_cast<std::uint64_t>(p);
}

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

bool RACE_AI_WIN64_ABI InlineDetour::Gateway(void* self, void* original_arg0,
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
      patch_size < 5 || expected_size < patch_size || expected_size > kLongestPrologue) {
    *error = "invalid detour request";
    return false;
  }
  bypass_original_.store(false, std::memory_order_release);
  const std::uint64_t site_address = AddressOf(site);
  if (site_address % 16 != 0) {
    *error = "hook site must be 16-byte aligned for an atomic prologue commit";
    return false;
  }
  std::uint8_t live[kLongestPrologue] = {};
  if (!platform::CopyProcess(site_address, live, expected_size) ||
      std::memcmp(live, expected, expected_size) != 0) {
    *error = "expected prologue bytes do not match the live image";
    return false;
  }
  site_ = site;
  callback_ = callback;
  floating_callback_ = floating_callback;
  active_.store(true, std::memory_order_release);
  const std::vector<std::uint8_t> gateway =
      MakeGateway(this, reinterpret_cast<std::uint64_t>(&InlineDetour::Gateway),
                  site, patch_size, expected, patch_size);
  if (!patch_.Install(site_address, expected, patch_size, gateway, error)) {
    active_.store(false, std::memory_order_release);
    return false;
  }
  return true;
}

bool InlineDetour::Restore(std::string* error) {
  bypass_original_.store(false, std::memory_order_release);
  active_.store(false, std::memory_order_release);
  return patch_.Remove(in_flight_, error);
}

}  // namespace race_ai::probe

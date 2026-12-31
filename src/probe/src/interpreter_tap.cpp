#include "interpreter_tap.hpp"

#include "race_ai/probe/platform.hpp"

#include <cstring>
#include <iterator>
#include <vector>

namespace race_ai::probe {
namespace {

constexpr std::size_t kPatchOffset = 8;
constexpr std::size_t kPatchSize = 5;
constexpr std::size_t kLongestSequence = 32;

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
  // callback. The saved r15 is at rsp+0x20 and old RSP+0xa8 at rsp+0x148.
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

void RACE_AI_WIN64_ABI InterpreterTap::Dispatch(void* call_context,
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
      expected_size < kPatchOffset + kPatchSize || expected_size > kLongestSequence) {
    *error = "invalid interpreter tap request";
    return false;
  }
  std::uint8_t live[kLongestSequence] = {};
  if (!platform::CopyProcess(interpreter_site, live, expected_size) ||
      std::memcmp(live, expected_site_bytes, expected_size) != 0) {
    *error = "expected interpreter bytes do not match the live image";
    return false;
  }
  callback_ = callback;
  current_.store(this, std::memory_order_release);
  active_.store(true, std::memory_order_release);
  const std::vector<std::uint8_t> gateway =
      MakeGateway(interpreter_site, expected_site_bytes, expected_size,
                  reinterpret_cast<std::uint64_t>(&InterpreterTap::Dispatch));
  if (!patch_.Install(interpreter_site + kPatchOffset,
                      expected_site_bytes + kPatchOffset, kPatchSize, gateway,
                      error)) {
    active_.store(false, std::memory_order_release);
    current_.store(nullptr, std::memory_order_release);
    return false;
  }
  return true;
}

bool InterpreterTap::Restore(std::string* error) {
  active_.store(false, std::memory_order_release);
  if (!patch_.Remove(in_flight_, error)) return false;
  current_.store(nullptr, std::memory_order_release);
  return true;
}

}  // namespace race_ai::probe

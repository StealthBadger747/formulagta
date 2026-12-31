#include "jump_patch.hpp"

#include "race_ai/probe/platform.hpp"

#include <algorithm>
#include <cstring>
#include <limits>

namespace race_ai::probe {
namespace {

constexpr std::size_t kJumpBytes = 5;

}  // namespace

bool JumpPatch::Install(std::uint64_t site, const std::uint8_t* original,
                        std::size_t bytes,
                        const std::vector<std::uint8_t>& gateway,
                        std::string* error) {
  if (installed() || bytes < kJumpBytes || bytes > sizeof(jump_) ||
      gateway.size() > code_patch::kBlockBytes) {
    *error = "invalid jump request";
    return false;
  }
  const char* problem = "";
  gateway_ = code_patch::AllocateNear(site, &problem);
  if (gateway_ == nullptr) {
    *error = problem;
    return false;
  }
  const auto distance = static_cast<std::int64_t>(
      reinterpret_cast<std::uint64_t>(gateway_) - (site + kJumpBytes));
  const auto relative = static_cast<std::int32_t>(distance);
  site_ = site;
  bytes_ = bytes;
  std::memcpy(original_, original, bytes);
  std::fill(std::begin(jump_), std::end(jump_), std::uint8_t{0xcc});
  jump_[0] = 0xe9;
  std::memcpy(jump_ + 1, &relative, sizeof(relative));

  bool ok = relative == distance;
  if (!ok) problem = "the gateway is out of reach";
  ok = ok && code_patch::Fill(gateway_, gateway.data(), gateway.size(),
                              &problem);
  ok = ok && code_patch::Exchange(site_, original_, jump_, bytes_, &problem);
  if (!ok) {
    *error = problem;
    code_patch::Free(gateway_);
    gateway_ = nullptr;
    return false;
  }
  installed_.store(true, std::memory_order_release);
  return true;
}

bool JumpPatch::Remove(const std::atomic<std::uint32_t>& in_flight,
                       std::string* error) {
  if (!installed()) {
    *error = "the hook is not installed";
    return false;
  }
  std::uint8_t live[sizeof(jump_)] = {};
  if (!platform::CopyProcess(site_, live, bytes_) ||
      std::memcmp(live, jump_, bytes_) != 0) {
    *error = "the hook site no longer contains our jump; left untouched";
    return false;
  }
  const char* problem = "";
  if (!code_patch::Exchange(site_, jump_, original_, bytes_, &problem)) {
    *error = problem;
    return false;
  }
  installed_.store(false, std::memory_order_release);
  // Whoever is still in the gateway gets the time to leave it.
  platform::SleepMs(250);
  for (unsigned attempt = 0;
       attempt < 1000 && in_flight.load(std::memory_order_acquire) != 0;
       ++attempt) {
    platform::SleepMs(1);
  }
  if (in_flight.load(std::memory_order_acquire) == 0) {
    code_patch::Free(gateway_);
  }
  gateway_ = nullptr;
  return true;
}

}  // namespace race_ai::probe

#include "interpreter_tap.hpp"
#include "gateway_unwind.hpp"
#include "thread_pause.hpp"

#include <windows.h>

#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <vector>

namespace race_ai::probe {
namespace {

constexpr std::size_t kGatewaySize = 0x1000;
constexpr std::size_t kPatchOffset = 8;
constexpr std::size_t kPatchSize = 5;

std::uint64_t AddressOf(const void* pointer) {
  return reinterpret_cast<std::uint64_t>(pointer);
}

void Append(std::vector<std::uint8_t>* code, std::initializer_list<std::uint8_t> bytes) {
  code->insert(code->end(), bytes.begin(), bytes.end());
}

void AppendU64(std::vector<std::uint8_t>* code, std::uint64_t value) {
  for (unsigned shift = 0; shift < 64; shift += 8) {
    code->push_back(static_cast<std::uint8_t>(value >> shift));
  }
}

void* AllocateGatewayNear(std::uint64_t target, std::wstring* error) {
  constexpr std::uint64_t kStep = 0x10000;
  constexpr std::uint64_t kMaxDistance = 0x70000000;
  const std::uint64_t origin = target & ~(kStep - 1);
  // Above the game if at all possible: only there can Windows be told that the
  // gateway belongs to the interpreter (WriteUnwind).
  for (const bool above : {true, false}) {
    for (std::uint64_t distance = kStep; distance < kMaxDistance;
         distance += kStep) {
      const std::uint64_t candidate =
          above ? origin + distance : origin - distance;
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

std::vector<std::uint8_t> MakeGateway(std::uint64_t site,
                                      const std::uint8_t* original,
                                      std::size_t original_size,
                                      InterpreterTap::Callback callback,
                                      std::size_t* covered) {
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
  // 16 pushes preserve alignment. old RSP+0xa8 equals current RSP+0x128.
  Append(&code, {0x48, 0x8b, 0x14, 0x24});
  Append(&code, {0x48, 0x8d, 0x8c, 0x24, 0x28, 0x01, 0x00, 0x00});
  Append(&code, {0x48, 0xb8});
  AppendU64(&code, AddressOf(callback));
  Append(&code, {0xff, 0xd0});
  // One more, because the address that the call returns to counts as well.
  *covered = code.size() + 1;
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

void __cdecl InterpreterTap::Dispatch(void* call_context, void* handler) noexcept {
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
  if (!Prepare(interpreter_site, expected_site_bytes, expected_size, callback,
               error)) {
    return false;
  }
  ThreadPause others;
  const char* problem = "";
  const bool written =
      others.Stop(AddressOf(site_), expected_size_, &problem) && Write(&problem);
  others.Resume();
  return Finish(written, problem, error);
}

bool InterpreterTap::Prepare(std::uint64_t interpreter_site,
                             const std::uint8_t* expected_site_bytes,
                             std::size_t expected_size, Callback callback,
                             std::string* error) {
  if (installed() || expected_site_bytes == nullptr || callback == nullptr ||
      expected_size < kPatchOffset + kPatchSize || expected_size > sizeof(expected_)) {
    *error = "invalid interpreter tap request";
    return false;
  }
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
  std::size_t covered = 0;
  const std::vector<std::uint8_t> gateway =
      MakeGateway(interpreter_site, expected_site_bytes, expected_size,
                  &InterpreterTap::Dispatch, &covered);
  if (gateway.size() > kUnwindEntryAt ||
      std::llabs(static_cast<long long>(AddressOf(gateway_) - interpreter_site)) >= INT32_MAX) {
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    *error = "interpreter gateway construction failed";
    return false;
  }
  std::memcpy(gateway_, gateway.data(), gateway.size());
  DWORD64 base = 0;
  const RUNTIME_FUNCTION* const interpreter =
      RtlLookupFunctionEntry(interpreter_site, &base, nullptr);
  // The lowest bit means that the entry only points to another one.
  const bool unwinds = interpreter != nullptr && base < AddressOf(gateway_) &&
                       AddressOf(gateway_) - base < 0xffff0000ull &&
                       (interpreter->UnwindData & 1u) == 0;
  if (unwinds) {
    WriteUnwind(static_cast<std::uint8_t*>(gateway_), base, expected_size, 0,
                covered, interpreter);
  }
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
  unwind_base_ = unwinds ? base : 0;
  return true;
}

CodeRange InterpreterTap::Replaced() const noexcept {
  return {AddressOf(site_), expected_size_};
}

bool InterpreterTap::Write(const char** problem) noexcept {
  // Another mod may have been here since Prepare.
  if (std::memcmp(site_, expected_, expected_size_) != 0) {
    *problem = "the bytes at the hook site changed before the jump was written";
    return false;
  }
  std::uint8_t replacement[kPatchSize] = {};
  replacement[0] = 0xe9;
  const std::uint64_t patch_site = AddressOf(site_) + kPatchOffset;
  const std::int32_t relative =
      static_cast<std::int32_t>(AddressOf(gateway_) - (patch_site + 5));
  std::memcpy(replacement + 1, &relative, sizeof(relative));
  active_.store(true, std::memory_order_release);
  const bool written =
      WriteCode(patch_site, replacement, sizeof(replacement), problem);
  if (!written) active_.store(false, std::memory_order_release);
  return written;
}

bool InterpreterTap::Finish(bool written, const char* problem,
                            std::string* error) {
  if (!written) {
    *error = problem;
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
    return false;
  }
  installed_.store(true, std::memory_order_release);
  if (unwind_base_ != 0) AddUnwind(gateway_, unwind_base_);
  return true;
}

bool InterpreterTap::Restore(std::string* error) {
  if (!installed() || site_ == nullptr) {
    *error = "interpreter tap is not installed";
    return false;
  }
  active_.store(false, std::memory_order_release);
  const std::uint64_t patch_site = AddressOf(site_) + kPatchOffset;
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
  Sleep(250);
  for (unsigned attempt = 0; attempt < 1000 && in_flight() != 0; ++attempt) {
    Sleep(1);
  }
  if (in_flight() == 0) {
    RemoveUnwind(gateway_);
    VirtualFree(gateway_, 0, MEM_RELEASE);
    gateway_ = nullptr;
  }
  current_.store(nullptr, std::memory_order_release);
  site_ = nullptr;
  return true;
}

}  // namespace race_ai::probe

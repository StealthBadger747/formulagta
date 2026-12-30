#include "race_ai/probe/platform.hpp"

#include <windows.h>
#include <psapi.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <system_error>

namespace race_ai::probe::platform {
namespace {

HANDLE AsHandle(std::intptr_t handle) {
  return reinterpret_cast<HANDLE>(handle);
}

std::filesystem::path ModuleDirectory(ModuleHandle module) {
  std::array<wchar_t, 32768> path{};
  const DWORD size =
      GetModuleFileNameW(static_cast<HMODULE>(module), path.data(),
                         static_cast<DWORD>(path.size()));
  if (size == 0 || size >= path.size()) return ".";
  const std::filesystem::path parent =
      std::filesystem::path(std::wstring(path.data(), size)).parent_path();
  return parent.empty() ? std::filesystem::path(".") : parent;
}

}  // namespace

std::uint32_t CurrentThreadId() noexcept { return GetCurrentThreadId(); }

void LowerThreadPriority() noexcept {
  SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
}

std::filesystem::path PrepareDataDirectory(ModuleHandle module) {
  const std::filesystem::path directory = ModuleDirectory(module) / "race_ai";
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  return directory;
}

bool File::OpenWriteTruncate(const std::filesystem::path& path) {
  Close();
  handle_ = reinterpret_cast<std::intptr_t>(
      CreateFileW(path.c_str(), GENERIC_WRITE,
                  FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, CREATE_ALWAYS,
                  FILE_ATTRIBUTE_NORMAL, nullptr));
  return is_open();
}

bool File::Write(const void* data, std::size_t bytes) {
  if (bytes == 0) return true;
  if (data == nullptr || !is_open()) return false;
  const auto* cursor = static_cast<const std::uint8_t*>(data);
  while (bytes != 0) {
    const DWORD chunk =
        static_cast<DWORD>(std::min<std::size_t>(bytes, 1024u * 1024u));
    DWORD written = 0;
    if (WriteFile(AsHandle(handle_), cursor, chunk, &written, nullptr) ==
            FALSE ||
        written != chunk) {
      return false;
    }
    cursor += chunk;
    bytes -= chunk;
  }
  return true;
}

bool File::Flush() {
  return is_open() && FlushFileBuffers(AsHandle(handle_)) != FALSE;
}

void File::Close() {
  if (is_open()) CloseHandle(AsHandle(handle_));
  handle_ = kNone;
}

std::vector<ImageCandidate> ImageCandidates() {
  std::vector<ImageCandidate> candidates;
  std::array<HMODULE, 2048> modules{};
  DWORD needed = 0;
  if (EnumProcessModules(GetCurrentProcess(), modules.data(),
                         static_cast<DWORD>(modules.size() * sizeof(HMODULE)),
                         &needed) != FALSE) {
    const std::size_t count =
        std::min<std::size_t>(modules.size(), needed / sizeof(HMODULE));
    for (std::size_t i = 0; i < count; ++i) {
      candidates.push_back({reinterpret_cast<std::uint64_t>(modules[i]), 0});
    }
  }
  // Launchers may map the game without telling Windows that it is a module.
  SYSTEM_INFO system{};
  GetNativeSystemInfo(&system);
  const std::uint64_t maximum =
      reinterpret_cast<std::uint64_t>(system.lpMaximumApplicationAddress);
  std::uint64_t address = 0x10000;
  while (address < maximum) {
    MEMORY_BASIC_INFORMATION memory{};
    if (VirtualQuery(reinterpret_cast<const void*>(address), &memory,
                     sizeof(memory)) == 0) {
      break;
    }
    const std::uint64_t region =
        reinterpret_cast<std::uint64_t>(memory.BaseAddress);
    if (memory.State == MEM_COMMIT && region % 0x10000 == 0 &&
        (memory.Protect & (PAGE_NOACCESS | PAGE_GUARD)) == 0) {
      candidates.push_back({region, 0});
    }
    const std::uint64_t next =
        region + std::max<SIZE_T>(memory.RegionSize, 0x1000);
    if (next <= address) break;
    address = next;
  }
  return candidates;
}

bool CopyProcess(std::uint64_t address, void* out, std::size_t bytes) noexcept {
  SIZE_T read = 0;
  return ReadProcessMemory(GetCurrentProcess(),
                           reinterpret_cast<const void*>(address), out, bytes,
                           &read) != FALSE &&
         read == bytes;
}

bool CopyGuarded(std::uint64_t address, void* out, std::size_t bytes) noexcept {
  __try {
    std::memcpy(out, reinterpret_cast<const void*>(address), bytes);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
}

bool WriteGuarded(std::uint64_t address, const void* data,
                  std::size_t bytes) noexcept {
  __try {
    std::memcpy(reinterpret_cast<void*>(address), data, bytes);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
}

std::uint64_t DataRegionBytes(std::uint64_t address,
                              bool writable_only) noexcept {
  MEMORY_BASIC_INFORMATION info{};
  if (VirtualQuery(reinterpret_cast<const void*>(address), &info,
                   sizeof(info)) == 0 ||
      info.State != MEM_COMMIT || (info.Protect & PAGE_GUARD) != 0) {
    return 0;
  }
  const DWORD protection = info.Protect & 0xffu;
  const bool fits = protection == PAGE_READWRITE ||
                    (!writable_only && (protection == PAGE_READONLY ||
                                        protection == PAGE_WRITECOPY));
  if (!fits) return 0;
  return reinterpret_cast<std::uint64_t>(info.BaseAddress) + info.RegionSize -
         address;
}

bool RunGuarded(GuardedFunction function, void* argument) noexcept {
  __try {
    function(argument);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
}

}  // namespace race_ai::probe::platform

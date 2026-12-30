#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <intrin.h>
#define RACE_AI_CDECL __cdecl
#define RACE_AI_CALLBACK __cdecl
#define RACE_AI_WINDOWS 1
#define RACE_AI_LINUX 0
#else
#include <x86intrin.h>
#include "pengvin_mod.h"
#define RACE_AI_CDECL __attribute__((ms_abi))
#define RACE_AI_CALLBACK
#define RACE_AI_WINDOWS 0
#define RACE_AI_LINUX 1
#endif

// The small platform seam of the probe: files, clocks and guarded title memory.
// The portable game logic and the core library never depend on Win32.
namespace race_ai::probe::platform {

#ifdef _WIN32
using ModuleHandle = HMODULE;
#else
using ModuleHandle = void*;
#endif

// --- Host / image identity (PengVIn on Linux) ---
#if RACE_AI_LINUX
void SetHost(const pengvin_host_api_t* host) noexcept;
const pengvin_host_api_t* Host() noexcept;
inline const pengvin_code_api_t* Code() noexcept {
  const pengvin_host_api_t* host = Host();
  return host != nullptr && host->code.near_alloc != nullptr ? &host->code : nullptr;
}
#else
inline const pengvin_host_api_t* Host() noexcept { return nullptr; }
#endif
std::uint64_t TitleBase() noexcept;
std::uint32_t TitleImageSize() noexcept;

// --- Clocks, threads, sleeps ---
void SleepMs(unsigned milliseconds) noexcept;
std::uint64_t NowMs() noexcept;
std::uint64_t UnixTimeMillis() noexcept;
std::uint32_t CurrentThreadId() noexcept;
void LowerThreadPriority() noexcept;
std::uint64_t CalibrateTscHz() noexcept;

struct UtcTime {
  unsigned year = 1970;
  unsigned month = 1;
  unsigned day = 1;
  unsigned hour = 0;
  unsigned minute = 0;
  unsigned second = 0;
  unsigned millis = 0;
};
UtcTime UtcNow() noexcept;

// --- Paths and files ---
std::filesystem::path ModuleDirectory(ModuleHandle module);
std::filesystem::path PrepareDataDirectory(ModuleHandle module);

bool EnsureDirectory(const std::filesystem::path& path);
bool FileExists(const std::filesystem::path& path);
bool RemoveFile(const std::filesystem::path& path);
bool RenameReplace(const std::filesystem::path& from,
                   const std::filesystem::path& to);
bool WriteFileAtomic(const std::filesystem::path& path, const void* data,
                     std::size_t bytes);

struct FileStamp {
  bool exists = false;
  std::uint64_t write_time = 0;
  std::uint64_t size = 0;
};
FileStamp StatFile(const std::filesystem::path& path) noexcept;
inline bool operator==(const FileStamp& a, const FileStamp& b) noexcept {
  return a.exists == b.exists && a.write_time == b.write_time &&
         a.size == b.size;
}
inline bool operator!=(const FileStamp& a, const FileStamp& b) noexcept {
  return !(a == b);
}

class File final {
 public:
  File() = default;
  ~File() { Close(); }
  File(const File&) = delete;
  File& operator=(const File&) = delete;

  bool OpenWriteTruncate(const std::filesystem::path& path);
  bool OpenRead(const std::filesystem::path& path);
  bool Write(const void* data, std::size_t bytes);
  bool Flush();
  void Close();
  [[nodiscard]] bool is_open() const noexcept;

 private:
#ifdef _WIN32
  HANDLE handle_ = INVALID_HANDLE_VALUE;
#else
  int fd_ = -1;
#endif
};

enum class BoundedReadResult { kOk, kMissing, kError };
BoundedReadResult ReadFileBounded(const std::filesystem::path& path,
                                  std::size_t max_bytes,
                                  std::string* out);

// --- Guarded title/process memory ---
// CopyProcess is an unrestricted readable-range copy (PE headers, fingerprints,
// dumps). CopyGuarded is used where a malformed title pointer must be ignored.
bool CopyProcess(std::uint64_t address, void* out, std::size_t bytes) noexcept;
bool CopyGuarded(std::uint64_t address, void* out, std::size_t bytes) noexcept;
bool DataRegionContains(std::uint64_t address, std::size_t bytes,
                        bool writable_only) noexcept;
bool WriteGuarded(std::uint64_t address, const void* data,
                  std::size_t bytes) noexcept;
bool AtomicOr32(std::uint64_t address, std::uint32_t mask,
                std::uint32_t* previous = nullptr) noexcept;
bool AtomicAnd32(std::uint64_t address, std::uint32_t mask,
                 std::uint32_t* previous = nullptr) noexcept;
bool AtomicCas32(std::uint64_t address, std::uint32_t expected,
                 std::uint32_t desired,
                 std::uint32_t* previous = nullptr) noexcept;
bool AtomicExchange32(std::uint64_t address, std::uint32_t value,
                      std::uint32_t* previous = nullptr) noexcept;

}  // namespace race_ai::probe::platform

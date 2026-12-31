#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

// For __rdtsc and _mm_pause.
#ifdef _MSC_VER
#include <intrin.h>
#else
#include <x86intrin.h>
#endif

// The calling convention of the game's own code, for functions it enters
// through generated code.
#ifdef _WIN32
#define RACE_AI_WIN64_ABI
#else
#define RACE_AI_WIN64_ABI __attribute__((ms_abi))
#endif

// What the probe needs from the system. No operating system header is included
// here. What standard C++ can do is written once, in platform.cpp; the rest is
// in platform_win32.cpp and platform_pengvin.cpp.
namespace race_ai::probe::platform {

// The HMODULE of the mod on Windows; null with PengVIn.
using ModuleHandle = void*;

// --- Clocks and threads ---
void SleepMs(unsigned milliseconds);
// Never goes back; only differences mean anything.
std::uint64_t NowMs() noexcept;
std::uint64_t UnixTimeMillis() noexcept;
std::uint64_t CalibrateTscHz();
std::uint32_t CurrentThreadId() noexcept;  // native
void LowerThreadPriority() noexcept;       // native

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
// Where the mod keeps its settings and logs; made if it is not there.
std::filesystem::path PrepareDataDirectory(ModuleHandle module);  // native

bool FileExists(const std::filesystem::path& path);
bool RemoveFile(const std::filesystem::path& path);
bool RenameReplace(const std::filesystem::path& from,
                   const std::filesystem::path& to);
// The file is either as it was or complete, also after a crash.
bool WriteFileAtomic(const std::filesystem::path& path, const void* data,
                     std::size_t bytes);

struct FileStamp {
  bool exists = false;
  std::int64_t write_time = 0;
  std::uint64_t size = 0;
};
FileStamp StatFile(const std::filesystem::path& path);
inline bool operator==(const FileStamp& a, const FileStamp& b) noexcept {
  return a.exists == b.exists && a.write_time == b.write_time &&
         a.size == b.size;
}
inline bool operator!=(const FileStamp& a, const FileStamp& b) noexcept {
  return !(a == b);
}

enum class BoundedReadResult { kOk, kMissing, kError };
BoundedReadResult ReadFileBounded(const std::filesystem::path& path,
                                  std::size_t max_bytes, std::string* out);

// A file being written. Native, since the standard library cannot make sure
// that what was written has reached the disk.
class File final {
 public:
  File() = default;
  ~File() { Close(); }
  File(const File&) = delete;
  File& operator=(const File&) = delete;

  bool OpenWriteTruncate(const std::filesystem::path& path);
  bool Write(const void* data, std::size_t bytes);
  bool Flush();
  void Close();
  [[nodiscard]] bool is_open() const noexcept { return handle_ != kNone; }

 private:
  // A HANDLE or a file descriptor; both use -1 for none.
  static constexpr std::intptr_t kNone = -1;
  std::intptr_t handle_ = kNone;
};

// --- The game's memory; safe for any address ---
struct ImageCandidate {
  std::uint64_t base = 0;
  // As the host states it, or 0 if only the image itself can tell.
  std::uint32_t image_size = 0;
};
// Where the game's program may be loaded.
std::vector<ImageCandidate> ImageCandidates();  // native

// Copies all of it or fails. CopyProcess also is for addresses that are likely
// to be wrong; CopyGuarded is the quick one, for hooks.
bool CopyProcess(std::uint64_t address, void* out,
                 std::size_t bytes) noexcept;  // native
bool CopyGuarded(std::uint64_t address, void* out,
                 std::size_t bytes) noexcept;  // native
bool WriteGuarded(std::uint64_t address, const void* data,
                  std::size_t bytes) noexcept;  // native

// How many bytes of plain data follow from this address on in its region. 0 if
// it is not there, is code or, with writable_only, cannot be written.
std::uint64_t DataRegionBytes(std::uint64_t address,
                              bool writable_only) noexcept;  // native
inline bool DataRegionContains(std::uint64_t address, std::size_t bytes,
                               bool writable_only) noexcept {
  const std::uint64_t there = DataRegionBytes(address, writable_only);
  return there != 0 && there >= bytes;
}

// Runs a function and returns false if it touched memory that is not there.
// The function is left on the spot then, so it must own nothing.
using GuardedFunction = void (*)(void* argument);
bool RunGuarded(GuardedFunction function, void* argument) noexcept;  // native

// False if the memory is not there or, for the exchange, not as expected.
bool AtomicOr32(std::uint64_t address, std::uint32_t mask) noexcept;
bool AtomicAnd32(std::uint64_t address, std::uint32_t mask) noexcept;
bool AtomicCas32(std::uint64_t address, std::uint32_t expected,
                 std::uint32_t desired) noexcept;
bool AtomicStore32(std::uint64_t address, std::uint32_t value) noexcept;

}  // namespace race_ai::probe::platform

#include "race_ai/probe/platform.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <system_error>
#include <thread>

#ifdef _WIN32
#else
#include <cerrno>
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#endif

namespace race_ai::probe::platform {
namespace {

#ifdef _WIN32
std::uint64_t FileTimeValue(const FILETIME& time) noexcept {
  return static_cast<std::uint64_t>(time.dwLowDateTime) |
         (static_cast<std::uint64_t>(time.dwHighDateTime) << 32);
}
#else
std::atomic<const pengvin_host_api_t*> g_host{nullptr};

int OpenReadOnly(const std::filesystem::path& path) {
  for (;;) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd >= 0 || errno != EINTR) return fd;
  }
}

struct AtomicOperation {
  std::uintptr_t address = 0;
  std::uint32_t operation = 0;
  std::uint32_t mask = 0;
  std::uint32_t expected = 0;
  std::uint32_t desired = 0;
  std::uint32_t previous = 0;
  bool ok = false;
};

enum : std::uint32_t {
  kAtomicOr = 0,
  kAtomicAnd = 1,
  kAtomicCas = 2,
  kAtomicExchange = 3,
};

void AtomicCallback(std::uintptr_t user) noexcept {
  auto* op = reinterpret_cast<AtomicOperation*>(user);
  auto* cell = reinterpret_cast<std::uint32_t*>(op->address);
  switch (op->operation) {
    case kAtomicOr:
      op->previous = __atomic_fetch_or(cell, op->mask, __ATOMIC_SEQ_CST);
      op->ok = true;
      break;
    case kAtomicAnd:
      op->previous = __atomic_fetch_and(cell, op->mask, __ATOMIC_SEQ_CST);
      op->ok = true;
      break;
    case kAtomicCas: {
      std::uint32_t expected = op->expected;
      const bool ok = __atomic_compare_exchange_n(
          cell, &expected, op->desired, false, __ATOMIC_SEQ_CST,
          __ATOMIC_SEQ_CST);
      op->previous = ok ? op->expected : expected;
      op->ok = ok;
      break;
    }
    case kAtomicExchange:
      op->previous = __atomic_exchange_n(cell, op->desired, __ATOMIC_SEQ_CST);
      op->ok = true;
      break;
    default:
      break;
  }
}

bool RunAtomic(AtomicOperation* op) noexcept {
  const pengvin_host_api_t* host = Host();
  if (host == nullptr || host->memory_ext.run_guarded == nullptr) return false;
  std::uint32_t signal = 0;
  std::uintptr_t address = 0;
  if (!host->memory_ext.run_guarded(host->memory_ext.ctx, &AtomicCallback,
                                    reinterpret_cast<std::uintptr_t>(op),
                                    &signal, &address)) {
    return false;
  }
  return true;
}

std::filesystem::path Utf8Path(pengvin_utf8_t text) {
  if (text.data == nullptr || text.len == 0) return {};
  return std::filesystem::path(
      std::string(reinterpret_cast<const char*>(text.data), text.len));
}

void CopyBundledFiles(const std::filesystem::path& from,
                      const std::filesystem::path& to) {
  std::error_code error;
  if (!std::filesystem::is_directory(from, error)) return;
  std::filesystem::recursive_directory_iterator it(
      from, std::filesystem::directory_options::skip_permission_denied, error);
  const std::filesystem::recursive_directory_iterator end;
  for (; !error && it != end; it.increment(error)) {
    const std::filesystem::path relative =
        std::filesystem::relative(it->path(), from, error);
    if (error || relative.empty()) {
      error.clear();
      continue;
    }
    const std::filesystem::path destination = to / relative;
    if (it->is_directory(error)) {
      std::filesystem::create_directories(destination, error);
    } else if (it->is_regular_file(error)) {
      if (!std::filesystem::exists(destination, error)) {
        std::filesystem::create_directories(destination.parent_path(), error);
        error.clear();
        std::filesystem::copy_file(
            it->path(), destination,
            std::filesystem::copy_options::skip_existing, error);
      }
    }
    error.clear();
  }
}
#endif

}  // namespace

#if RACE_AI_LINUX
void SetHost(const pengvin_host_api_t* host) noexcept {
  g_host.store(host, std::memory_order_release);
}

const pengvin_host_api_t* Host() noexcept {
  return g_host.load(std::memory_order_acquire);
}
#endif

std::uint64_t TitleBase() noexcept {
#if RACE_AI_LINUX
  const pengvin_host_api_t* host = Host();
  return host != nullptr ? static_cast<std::uint64_t>(host->title_base) : 0;
#else
  return 0;
#endif
}

std::uint32_t TitleImageSize() noexcept {
#if RACE_AI_LINUX
  const pengvin_host_api_t* host = Host();
  return host != nullptr ? host->title_image_size : 0;
#else
  return 0;
#endif
}

void SleepMs(unsigned milliseconds) noexcept {
#ifdef _WIN32
  Sleep(milliseconds);
#else
  struct timespec duration{};
  duration.tv_sec = milliseconds / 1000u;
  duration.tv_nsec = static_cast<long>(milliseconds % 1000u) * 1000000L;
  while (nanosleep(&duration, &duration) != 0 && errno == EINTR) {
  }
#endif
}

std::uint64_t NowMs() noexcept {
#ifdef _WIN32
  return GetTickCount64();
#else
  struct timespec now{};
  clock_gettime(CLOCK_MONOTONIC, &now);
  return static_cast<std::uint64_t>(now.tv_sec) * 1000ull +
         static_cast<std::uint64_t>(now.tv_nsec) / 1000000ull;
#endif
}

std::uint64_t UnixTimeMillis() noexcept {
#ifdef _WIN32
  FILETIME file_time{};
  GetSystemTimePreciseAsFileTime(&file_time);
  const std::uint64_t value = FileTimeValue(file_time);
  constexpr std::uint64_t kUnixEpochInFileTime = 116444736000000000ull;
  return value < kUnixEpochInFileTime
             ? 0
             : (value - kUnixEpochInFileTime) / 10000ull;
#else
  struct timespec now{};
  clock_gettime(CLOCK_REALTIME, &now);
  return static_cast<std::uint64_t>(now.tv_sec) * 1000ull +
         static_cast<std::uint64_t>(now.tv_nsec) / 1000000ull;
#endif
}

std::uint32_t CurrentThreadId() noexcept {
#ifdef _WIN32
  return static_cast<std::uint32_t>(GetCurrentThreadId());
#else
  const pengvin_host_api_t* host = Host();
  if (host != nullptr && host->memory.win32_tid != nullptr) {
    const std::uint32_t id = host->memory.win32_tid();
    if (id != 0) return id;
  }
  return static_cast<std::uint32_t>(::syscall(SYS_gettid));
#endif
}

void LowerThreadPriority() noexcept {
#ifdef _WIN32
  SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#else
  setpriority(PRIO_PROCESS, static_cast<id_t>(::syscall(SYS_gettid)), 5);
#endif
}

std::uint64_t CalibrateTscHz() noexcept {
#ifdef _WIN32
  LARGE_INTEGER frequency{};
  LARGE_INTEGER start{};
  LARGE_INTEGER end{};
  QueryPerformanceFrequency(&frequency);
  const std::uint64_t tsc_start = __rdtsc();
  QueryPerformanceCounter(&start);
  Sleep(50);
  QueryPerformanceCounter(&end);
  const std::uint64_t tsc_end = __rdtsc();
  const std::uint64_t elapsed =
      static_cast<std::uint64_t>(end.QuadPart - start.QuadPart);
  return elapsed == 0 ? 0
                      : (tsc_end - tsc_start) *
                            static_cast<std::uint64_t>(frequency.QuadPart) /
                            elapsed;
#else
  struct timespec start{};
  struct timespec end{};
  const std::uint64_t tsc_start = __rdtsc();
  clock_gettime(CLOCK_MONOTONIC, &start);
  SleepMs(50);
  clock_gettime(CLOCK_MONOTONIC, &end);
  const std::uint64_t tsc_end = __rdtsc();
  const std::uint64_t start_ns =
      static_cast<std::uint64_t>(start.tv_sec) * 1000000000ull +
      static_cast<std::uint64_t>(start.tv_nsec);
  const std::uint64_t end_ns =
      static_cast<std::uint64_t>(end.tv_sec) * 1000000000ull +
      static_cast<std::uint64_t>(end.tv_nsec);
  const std::uint64_t elapsed = end_ns > start_ns ? end_ns - start_ns : 0;
  return elapsed == 0 ? 0 : (tsc_end - tsc_start) * 1000000000ull / elapsed;
#endif
}

UtcTime UtcNow() noexcept {
#ifdef _WIN32
  SYSTEMTIME now{};
  GetSystemTime(&now);
  UtcTime result;
  result.year = now.wYear;
  result.month = now.wMonth;
  result.day = now.wDay;
  result.hour = now.wHour;
  result.minute = now.wMinute;
  result.second = now.wSecond;
  result.millis = now.wMilliseconds;
  return result;
#else
  struct timespec now{};
  clock_gettime(CLOCK_REALTIME, &now);
  struct tm broken{};
  gmtime_r(&now.tv_sec, &broken);
  UtcTime result;
  result.year = static_cast<unsigned>(broken.tm_year + 1900);
  result.month = static_cast<unsigned>(broken.tm_mon + 1);
  result.day = static_cast<unsigned>(broken.tm_mday);
  result.hour = static_cast<unsigned>(broken.tm_hour);
  result.minute = static_cast<unsigned>(broken.tm_min);
  result.second = static_cast<unsigned>(broken.tm_sec);
  result.millis = static_cast<unsigned>(now.tv_nsec / 1000000L);
  return result;
#endif
}

std::filesystem::path ModuleDirectory(ModuleHandle module) {
#ifdef _WIN32
  std::array<wchar_t, 32768> path{};
  const DWORD size = GetModuleFileNameW(module, path.data(),
                                        static_cast<DWORD>(path.size()));
  if (size == 0 || size >= path.size()) {
    return L".";
  }
  std::filesystem::path result(std::wstring(path.data(), size));
  const std::filesystem::path parent = result.parent_path();
  return parent.empty() ? std::filesystem::path(L".") : parent;
#else
  const pengvin_host_api_t* host = Host();
  if (host != nullptr) {
    const std::filesystem::path dir = Utf8Path(host->mod_dir);
    if (!dir.empty()) return dir;
  }
  (void)module;
  return std::filesystem::current_path();
#endif
}

std::filesystem::path PrepareDataDirectory(ModuleHandle module) {
#ifdef _WIN32
  const std::filesystem::path directory =
      ModuleDirectory(module) / L"race_ai";
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  return directory;
#else
  const pengvin_host_api_t* host = Host();
  if (host != nullptr && host->data_dir.len != 0) {
    const std::filesystem::path directory = Utf8Path(host->data_dir);
    if (!directory.empty()) {
      EnsureDirectory(directory);
      const std::filesystem::path base_dir = ModuleDirectory(module);
      const std::filesystem::path bundled = base_dir / "race_ai";
      if (FileExists(bundled / "car_catalog.json")) {
        CopyBundledFiles(bundled, directory);
      } else if (FileExists(base_dir / "car_catalog.json")) {
        CopyBundledFiles(base_dir, directory);
      }
      return directory;
    }
  }
  const std::filesystem::path fallback =
      ModuleDirectory(module) / "race_ai";
  EnsureDirectory(fallback);
  return fallback;
#endif
}

bool EnsureDirectory(const std::filesystem::path& path) {
  std::error_code error;
  std::filesystem::create_directories(path, error);
  return std::filesystem::is_directory(path, error);
}

bool FileExists(const std::filesystem::path& path) {
#ifdef _WIN32
  const DWORD attributes = GetFileAttributesW(path.c_str());
  return attributes != INVALID_FILE_ATTRIBUTES &&
         (attributes & FILE_ATTRIBUTE_DIRECTORY) == 0;
#else
  std::error_code error;
  return std::filesystem::is_regular_file(path, error);
#endif
}

bool RemoveFile(const std::filesystem::path& path) {
#ifdef _WIN32
  return DeleteFileW(path.c_str()) != FALSE;
#else
  return ::unlink(path.c_str()) == 0;
#endif
}

bool RenameReplace(const std::filesystem::path& from,
                   const std::filesystem::path& to) {
#ifdef _WIN32
  return MoveFileExW(from.c_str(), to.c_str(),
                     MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) !=
         FALSE;
#else
  return ::rename(from.c_str(), to.c_str()) == 0;
#endif
}

bool WriteFileAtomic(const std::filesystem::path& path, const void* data,
                     std::size_t bytes) {
  std::filesystem::path temporary = path;
#ifdef _WIN32
  temporary += L".tmp.";
  temporary += std::to_wstring(GetCurrentProcessId());
#else
  temporary += ".tmp.";
  temporary += std::to_string(static_cast<long long>(::getpid()));
#endif
  File file;
  if (!file.OpenWriteTruncate(temporary)) return false;
  bool ok = bytes == 0 || file.Write(data, bytes);
  if (ok) ok = file.Flush();
  file.Close();
  if (!ok || !RenameReplace(temporary, path)) {
    RemoveFile(temporary);
    return false;
  }
  return true;
}

FileStamp StatFile(const std::filesystem::path& path) noexcept {
  FileStamp result;
#ifdef _WIN32
  WIN32_FILE_ATTRIBUTE_DATA info{};
  if (GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &info) ==
      FALSE) {
    return result;
  }
  result.exists = true;
  result.write_time = FileTimeValue(info.ftLastWriteTime);
  result.size = (static_cast<std::uint64_t>(info.nFileSizeHigh) << 32) |
                info.nFileSizeLow;
#else
  struct stat info{};
  if (::stat(path.c_str(), &info) != 0) return result;
  result.exists = true;
  result.write_time = static_cast<std::uint64_t>(info.st_mtim.tv_sec) *
                          1000000000ull +
                      static_cast<std::uint64_t>(info.st_mtim.tv_nsec);
  result.size = static_cast<std::uint64_t>(info.st_size);
#endif
  return result;
}

bool File::OpenWriteTruncate(const std::filesystem::path& path) {
  Close();
#ifdef _WIN32
  handle_ = CreateFileW(path.c_str(), GENERIC_WRITE,
                        FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr,
                        CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
  return handle_ != INVALID_HANDLE_VALUE;
#else
  for (;;) {
    fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd_ >= 0 || errno != EINTR) return fd_ >= 0;
  }
#endif
}

bool File::OpenRead(const std::filesystem::path& path) {
  Close();
#ifdef _WIN32
  handle_ = CreateFileW(path.c_str(), GENERIC_READ,
                        FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                        nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL,
                        nullptr);
  return handle_ != INVALID_HANDLE_VALUE;
#else
  fd_ = OpenReadOnly(path);
  return fd_ >= 0;
#endif
}

bool File::Write(const void* data, std::size_t bytes) {
  if (bytes == 0) return true;
  if (data == nullptr || !is_open()) return false;
  const auto* cursor = static_cast<const std::uint8_t*>(data);
#ifdef _WIN32
  while (bytes != 0) {
    const DWORD chunk =
        static_cast<DWORD>(std::min<std::size_t>(bytes, 1024u * 1024u));
    DWORD written = 0;
    if (WriteFile(handle_, cursor, chunk, &written, nullptr) == FALSE ||
        written != chunk) {
      return false;
    }
    cursor += chunk;
    bytes -= chunk;
  }
  return true;
#else
  while (bytes != 0) {
    const ssize_t written = ::write(fd_, cursor, bytes);
    if (written < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if (written == 0) return false;
    cursor += written;
    bytes -= static_cast<std::size_t>(written);
  }
  return true;
#endif
}

bool File::Flush() {
  if (!is_open()) return false;
#ifdef _WIN32
  return FlushFileBuffers(handle_) != FALSE;
#else
  return ::fsync(fd_) == 0;
#endif
}

void File::Close() {
#ifdef _WIN32
  if (handle_ != INVALID_HANDLE_VALUE) {
    CloseHandle(handle_);
    handle_ = INVALID_HANDLE_VALUE;
  }
#else
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
#endif
}

bool File::is_open() const noexcept {
#ifdef _WIN32
  return handle_ != INVALID_HANDLE_VALUE;
#else
  return fd_ >= 0;
#endif
}

BoundedReadResult ReadFileBounded(const std::filesystem::path& path,
                                  std::size_t max_bytes, std::string* out) {
  if (out == nullptr) return BoundedReadResult::kError;
  out->clear();
#ifdef _WIN32
  HANDLE file =
      CreateFileW(path.c_str(), GENERIC_READ,
                  FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                  nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (file == INVALID_HANDLE_VALUE) {
    const DWORD error = GetLastError();
    if (error == ERROR_FILE_NOT_FOUND || error == ERROR_PATH_NOT_FOUND) {
      return BoundedReadResult::kMissing;
    }
    return BoundedReadResult::kError;
  }
  LARGE_INTEGER size{};
  if (GetFileSizeEx(file, &size) == FALSE || size.QuadPart < 0 ||
      static_cast<unsigned long long>(size.QuadPart) > max_bytes) {
    CloseHandle(file);
    return BoundedReadResult::kError;
  }
  out->resize(static_cast<std::size_t>(size.QuadPart));
  std::size_t total = 0;
  while (total < out->size()) {
    const std::size_t remaining = out->size() - total;
    const DWORD want =
        static_cast<DWORD>(std::min<std::size_t>(remaining, 1024u * 1024u));
    DWORD read = 0;
    if (ReadFile(file, out->data() + total, want, &read, nullptr) == FALSE ||
        read == 0) {
      CloseHandle(file);
      out->clear();
      return BoundedReadResult::kError;
    }
    total += read;
  }
  CloseHandle(file);
  return BoundedReadResult::kOk;
#else
  const int fd = OpenReadOnly(path);
  if (fd < 0) {
    return (errno == ENOENT || errno == ENOTDIR)
               ? BoundedReadResult::kMissing
               : BoundedReadResult::kError;
  }
  struct stat info{};
  if (::fstat(fd, &info) != 0 || info.st_size < 0 ||
      static_cast<std::uint64_t>(info.st_size) > max_bytes) {
    ::close(fd);
    return BoundedReadResult::kError;
  }
  out->resize(static_cast<std::size_t>(info.st_size));
  std::size_t total = 0;
  while (total < out->size()) {
    const ssize_t got = ::read(fd, out->data() + total, out->size() - total);
    if (got < 0) {
      if (errno == EINTR) continue;
      ::close(fd);
      out->clear();
      return BoundedReadResult::kError;
    }
    if (got == 0) {
      ::close(fd);
      out->clear();
      return BoundedReadResult::kError;
    }
    total += static_cast<std::size_t>(got);
  }
  ::close(fd);
  return BoundedReadResult::kOk;
#endif
}

bool CopyProcess(std::uint64_t address, void* out, std::size_t bytes) noexcept {
  if (out == nullptr && bytes != 0) return false;
#ifdef _WIN32
  SIZE_T read = 0;
  return ReadProcessMemory(GetCurrentProcess(),
                           reinterpret_cast<const void*>(address), out, bytes,
                           &read) != FALSE &&
         read == bytes;
#else
  const pengvin_host_api_t* host = Host();
  return host != nullptr && host->memory.read != nullptr &&
         host->memory.read(static_cast<uintptr_t>(address),
                           static_cast<std::uint8_t*>(out), bytes);
#endif
}

bool CopyGuarded(std::uint64_t address, void* out, std::size_t bytes) noexcept {
  if (out == nullptr && bytes != 0) return false;
  if (bytes == 0) return true;
#ifdef _WIN32
  __try {
    std::memcpy(out, reinterpret_cast<const void*>(address), bytes);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
#else
  return CopyProcess(address, out, bytes);
#endif
}

bool DataRegionContains(std::uint64_t address, std::size_t bytes,
                        bool writable_only) noexcept {
#ifdef _WIN32
  MEMORY_BASIC_INFORMATION info{};
  if (VirtualQuery(reinterpret_cast<const void*>(address), &info,
                   sizeof(info)) == 0 ||
      info.State != MEM_COMMIT) {
    return false;
  }
  const DWORD protection = info.Protect & 0xffu;
  if (writable_only
          ? protection != PAGE_READWRITE
          : (protection != PAGE_READONLY && protection != PAGE_READWRITE &&
             protection != PAGE_WRITECOPY)) {
    return false;
  }
  const std::uint64_t start =
      reinterpret_cast<std::uint64_t>(info.BaseAddress);
  return address >= start && address - start + bytes <= info.RegionSize;
#else
  const pengvin_host_api_t* host = Host();
  if (host == nullptr || host->regions.query == nullptr) return false;
  pengvin_memory_region_t region{};
  region.size = static_cast<std::uint32_t>(sizeof(region));
  if (!host->regions.query(host->regions.ctx, static_cast<uintptr_t>(address),
                           &region) ||
      region.state != PENGVIN_MEM_COMMIT) {
    return false;
  }
  constexpr std::uint32_t kPageReadOnly = 0x02;
  constexpr std::uint32_t kPageReadWrite = 0x04;
  constexpr std::uint32_t kPageWriteCopy = 0x08;
  const std::uint32_t protection = region.protect & 0xffu;
  if (writable_only
          ? protection != kPageReadWrite
          : (protection != kPageReadOnly && protection != kPageReadWrite &&
             protection != kPageWriteCopy)) {
    return false;
  }
  return address >= region.base &&
         address - region.base + bytes <= region.region_size;
#endif
}

bool WriteGuarded(std::uint64_t address, const void* data,
                  std::size_t bytes) noexcept {
  if (data == nullptr && bytes != 0) return false;
  if (bytes == 0) return true;
#ifdef _WIN32
  __try {
    std::memcpy(reinterpret_cast<void*>(address), data, bytes);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
#else
  const pengvin_host_api_t* host = Host();
  return host != nullptr && host->memory.write != nullptr &&
         host->memory.write(static_cast<uintptr_t>(address),
                            static_cast<const std::uint8_t*>(data), bytes);
#endif
}

bool AtomicOr32(std::uint64_t address, std::uint32_t mask,
                std::uint32_t* previous) noexcept {
#ifdef _WIN32
  __try {
    auto* cell = reinterpret_cast<volatile long*>(address);
    const long old = _InterlockedOr(cell, static_cast<long>(mask));
    if (previous != nullptr) *previous = static_cast<std::uint32_t>(old);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
#else
  AtomicOperation op;
  op.address = static_cast<std::uintptr_t>(address);
  op.operation = kAtomicOr;
  op.mask = mask;
  if (!RunAtomic(&op)) return false;
  if (previous != nullptr) *previous = op.previous;
  return true;
#endif
}

bool AtomicAnd32(std::uint64_t address, std::uint32_t mask,
                 std::uint32_t* previous) noexcept {
#ifdef _WIN32
  __try {
    auto* cell = reinterpret_cast<volatile long*>(address);
    const long old = _InterlockedAnd(cell, static_cast<long>(mask));
    if (previous != nullptr) *previous = static_cast<std::uint32_t>(old);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
#else
  AtomicOperation op;
  op.address = static_cast<std::uintptr_t>(address);
  op.operation = kAtomicAnd;
  op.mask = mask;
  if (!RunAtomic(&op)) return false;
  if (previous != nullptr) *previous = op.previous;
  return true;
#endif
}

bool AtomicCas32(std::uint64_t address, std::uint32_t expected,
                 std::uint32_t desired, std::uint32_t* previous) noexcept {
#ifdef _WIN32
  __try {
    auto* cell = reinterpret_cast<volatile long*>(address);
    const long old = _InterlockedCompareExchange(
        cell, static_cast<long>(desired), static_cast<long>(expected));
    if (previous != nullptr) *previous = static_cast<std::uint32_t>(old);
    return old == static_cast<long>(expected);
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
#else
  AtomicOperation op;
  op.address = static_cast<std::uintptr_t>(address);
  op.operation = kAtomicCas;
  op.expected = expected;
  op.desired = desired;
  if (!RunAtomic(&op)) return false;
  if (previous != nullptr) *previous = op.previous;
  return op.ok;
#endif
}

bool AtomicExchange32(std::uint64_t address, std::uint32_t value,
                      std::uint32_t* previous) noexcept {
#ifdef _WIN32
  __try {
    auto* cell = reinterpret_cast<volatile long*>(address);
    const long old = _InterlockedExchange(cell, static_cast<long>(value));
    if (previous != nullptr) *previous = static_cast<std::uint32_t>(old);
    return true;
  } __except (EXCEPTION_EXECUTE_HANDLER) {
    return false;
  }
#else
  AtomicOperation op;
  op.address = static_cast<std::uintptr_t>(address);
  op.operation = kAtomicExchange;
  op.desired = value;
  if (!RunAtomic(&op)) return false;
  if (previous != nullptr) *previous = op.previous;
  return true;
#endif
}

}  // namespace race_ai::probe::platform

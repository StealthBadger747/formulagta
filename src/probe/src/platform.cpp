#include "race_ai/probe/platform.hpp"

#include <atomic>
#include <chrono>
#include <ctime>
#include <fstream>
#include <system_error>
#include <thread>

namespace race_ai::probe::platform {
namespace {

namespace fs = std::filesystem;
using Cell = std::atomic<std::uint32_t>;
static_assert(sizeof(Cell) == sizeof(std::uint32_t) &&
              Cell::is_always_lock_free);

struct AtomicRequest {
  Cell* cell;
  std::uint32_t value;
  std::uint32_t expected;
  bool done;
};

bool RunAtomic(std::uint64_t address, std::uint32_t value,
               std::uint32_t expected, GuardedFunction function) noexcept {
  AtomicRequest request{reinterpret_cast<Cell*>(address), value, expected,
                        true};
  return RunGuarded(function, &request) && request.done;
}

}  // namespace

void SleepMs(unsigned milliseconds) {
  std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

std::uint64_t NowMs() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

std::uint64_t UnixTimeMillis() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
}

std::uint64_t CalibrateTscHz() {
  const std::uint64_t tsc_start = __rdtsc();
  const auto start = std::chrono::steady_clock::now();
  SleepMs(50);
  const auto end = std::chrono::steady_clock::now();
  const std::uint64_t tsc_end = __rdtsc();
  const double seconds = std::chrono::duration<double>(end - start).count();
  return seconds > 0.0 ? static_cast<std::uint64_t>(
                             static_cast<double>(tsc_end - tsc_start) / seconds)
                       : 0;
}

UtcTime UtcNow() noexcept {
  const std::uint64_t now = UnixTimeMillis();
  const auto seconds = static_cast<std::time_t>(now / 1000u);
  std::tm parts{};
#ifdef _WIN32
  gmtime_s(&parts, &seconds);
#else
  gmtime_r(&seconds, &parts);
#endif
  UtcTime result;
  result.year = static_cast<unsigned>(parts.tm_year + 1900);
  result.month = static_cast<unsigned>(parts.tm_mon + 1);
  result.day = static_cast<unsigned>(parts.tm_mday);
  result.hour = static_cast<unsigned>(parts.tm_hour);
  result.minute = static_cast<unsigned>(parts.tm_min);
  result.second = static_cast<unsigned>(parts.tm_sec);
  result.millis = static_cast<unsigned>(now % 1000u);
  return result;
}

bool FileExists(const fs::path& path) {
  std::error_code error;
  return fs::is_regular_file(path, error);
}

bool RemoveFile(const fs::path& path) {
  std::error_code error;
  return fs::remove(path, error);
}

bool RenameReplace(const fs::path& from, const fs::path& to) {
  std::error_code error;
  fs::rename(from, to, error);
  return !error;
}

bool WriteFileAtomic(const fs::path& path, const void* data,
                     std::size_t bytes) {
  fs::path temporary = path;
  temporary += ".tmp";
  File file;
  if (!file.OpenWriteTruncate(temporary)) return false;
  const bool written = file.Write(data, bytes) && file.Flush();
  file.Close();
  if (written && RenameReplace(temporary, path)) return true;
  RemoveFile(temporary);
  return false;
}

FileStamp StatFile(const fs::path& path) {
  std::error_code error;
  const std::uint64_t size = fs::file_size(path, error);
  if (error) return {};
  const auto written = fs::last_write_time(path, error);
  if (error) return {};
  return {true,
          static_cast<std::int64_t>(written.time_since_epoch().count()), size};
}

BoundedReadResult ReadFileBounded(const fs::path& path, std::size_t max_bytes,
                                  std::string* out) {
  if (out == nullptr) return BoundedReadResult::kError;
  out->clear();
  std::error_code error;
  if (!fs::exists(path, error)) {
    return error ? BoundedReadResult::kError : BoundedReadResult::kMissing;
  }
  const std::uintmax_t size = fs::file_size(path, error);
  if (error || size > max_bytes) return BoundedReadResult::kError;
  std::ifstream file(path, std::ios::binary);
  out->resize(static_cast<std::size_t>(size));
  if (!file || !file.read(out->data(), static_cast<std::streamsize>(size))) {
    out->clear();
    return BoundedReadResult::kError;
  }
  return BoundedReadResult::kOk;
}

bool AtomicOr32(std::uint64_t address, std::uint32_t mask) noexcept {
  return RunAtomic(address, mask, 0, [](void* argument) {
    auto* request = static_cast<AtomicRequest*>(argument);
    request->cell->fetch_or(request->value);
  });
}

bool AtomicAnd32(std::uint64_t address, std::uint32_t mask) noexcept {
  return RunAtomic(address, mask, 0, [](void* argument) {
    auto* request = static_cast<AtomicRequest*>(argument);
    request->cell->fetch_and(request->value);
  });
}

bool AtomicCas32(std::uint64_t address, std::uint32_t expected,
                 std::uint32_t desired) noexcept {
  return RunAtomic(address, desired, expected, [](void* argument) {
    auto* request = static_cast<AtomicRequest*>(argument);
    request->done = request->cell->compare_exchange_strong(request->expected,
                                                           request->value);
  });
}

bool AtomicStore32(std::uint64_t address, std::uint32_t value) noexcept {
  return RunAtomic(address, value, 0, [](void* argument) {
    auto* request = static_cast<AtomicRequest*>(argument);
    request->cell->store(request->value);
  });
}

}  // namespace race_ai::probe::platform

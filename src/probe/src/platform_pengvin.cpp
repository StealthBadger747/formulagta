#include "race_ai/probe/platform.hpp"

#include "pengvin_host.hpp"

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <string>
#include <system_error>

namespace race_ai::probe {
namespace pengvin {
namespace {

std::atomic<const pengvin_host_api_t*> g_host{nullptr};

}  // namespace

void SetHost(const pengvin_host_api_t* host) noexcept {
  g_host.store(host, std::memory_order_release);
}

const pengvin_host_api_t* Host() noexcept {
  return g_host.load(std::memory_order_acquire);
}

}  // namespace pengvin

namespace platform {
namespace {

namespace fs = std::filesystem;
using pengvin::Host;

fs::path PathOf(pengvin_utf8_t text) {
  if (text.data == nullptr) return {};
  return std::string(reinterpret_cast<const char*>(text.data), text.len);
}

int Descriptor(std::intptr_t handle) { return static_cast<int>(handle); }

}  // namespace

std::uint32_t CurrentThreadId() noexcept {
  // The game's own threads are known by the number the game sees.
  const std::uint32_t id = Host()->memory.win32_tid();
  return id != 0 ? id : static_cast<std::uint32_t>(::syscall(SYS_gettid));
}

void LowerThreadPriority() noexcept {
  setpriority(PRIO_PROCESS, static_cast<id_t>(::syscall(SYS_gettid)), 5);
}

fs::path PrepareDataDirectory(ModuleHandle) {
  const fs::path directory = PathOf(Host()->data_dir);
  std::error_code error;
  fs::create_directories(directory, error);
  // The package itself may be read-only, so the files that come with it are
  // copied. What the player already has there is left as it is. Not fs::copy:
  // that would make the new folders read-only too.
  const fs::path bundled = PathOf(Host()->mod_dir) / "race_ai";
  fs::recursive_directory_iterator entry(bundled, error);
  for (; !error && entry != fs::recursive_directory_iterator();
       entry.increment(error)) {
    std::error_code skipped;
    if (!entry->is_regular_file(skipped)) continue;
    const fs::path to = directory / entry->path().lexically_relative(bundled);
    fs::create_directories(to.parent_path(), skipped);
    if (fs::copy_file(entry->path(), to, fs::copy_options::skip_existing,
                      skipped)) {
      // The copy takes over the permissions, and the player may edit it.
      fs::permissions(to, fs::perms::owner_write, fs::perm_options::add,
                      skipped);
    }
  }
  return directory;
}

bool File::OpenWriteTruncate(const fs::path& path) {
  Close();
  do {
    handle_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC,
                     0644);
  } while (!is_open() && errno == EINTR);
  return is_open();
}

bool File::Write(const void* data, std::size_t bytes) {
  if (bytes == 0) return true;
  if (data == nullptr || !is_open()) return false;
  const auto* cursor = static_cast<const std::uint8_t*>(data);
  while (bytes != 0) {
    const ssize_t written = ::write(Descriptor(handle_), cursor, bytes);
    if (written < 0 && errno == EINTR) continue;
    if (written <= 0) return false;
    cursor += written;
    bytes -= static_cast<std::size_t>(written);
  }
  return true;
}

bool File::Flush() { return is_open() && ::fsync(Descriptor(handle_)) == 0; }

void File::Close() {
  if (is_open()) ::close(Descriptor(handle_));
  handle_ = kNone;
}

std::vector<ImageCandidate> ImageCandidates() {
  return {{Host()->title_base, Host()->title_image_size}};
}

bool CopyProcess(std::uint64_t address, void* out, std::size_t bytes) noexcept {
  return Host()->memory.read(address, static_cast<std::uint8_t*>(out), bytes);
}

bool CopyGuarded(std::uint64_t address, void* out, std::size_t bytes) noexcept {
  return CopyProcess(address, out, bytes);
}

bool WriteGuarded(std::uint64_t address, const void* data,
                  std::size_t bytes) noexcept {
  return Host()->memory.write(address, static_cast<const std::uint8_t*>(data),
                              bytes);
}

std::uint64_t DataRegionBytes(std::uint64_t address,
                              bool writable_only) noexcept {
  // PengVIn answers in the values of VirtualQuery.
  constexpr std::uint32_t kReadOnly = 0x02;
  constexpr std::uint32_t kReadWrite = 0x04;
  constexpr std::uint32_t kWriteCopy = 0x08;
  constexpr std::uint32_t kGuard = 0x100;
  const pengvin_regions_api_t& regions = Host()->regions;
  pengvin_memory_region_t region{};
  region.size = sizeof(region);
  if (!regions.query(regions.ctx, address, &region) ||
      region.state != PENGVIN_MEM_COMMIT || (region.protect & kGuard) != 0) {
    return 0;
  }
  const std::uint32_t protection = region.protect & 0xffu;
  const bool fits =
      protection == kReadWrite ||
      (!writable_only && (protection == kReadOnly || protection == kWriteCopy));
  return fits ? region.base + region.region_size - address : 0;
}

bool RunGuarded(GuardedFunction function, void* argument) noexcept {
  struct Call {
    GuardedFunction function;
    void* argument;
  } call{function, argument};
  const pengvin_memory_ext_api_t& memory = Host()->memory_ext;
  std::uint32_t signal = 0;
  std::uintptr_t address = 0;
  return memory.run_guarded(
      memory.ctx,
      [](std::uintptr_t user) {
        const auto* wanted = reinterpret_cast<const Call*>(user);
        wanted->function(wanted->argument);
      },
      reinterpret_cast<std::uintptr_t>(&call), &signal, &address);
}

}  // namespace platform
}  // namespace race_ai::probe

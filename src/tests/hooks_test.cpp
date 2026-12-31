// The hooks, the script watch and the file helpers as built for PengVIn.
#include "check.hpp"
#include "inline_detour.hpp"
#include "interpreter_tap.hpp"
#include "pengvin_host.hpp"
#include "race_ai/probe/native_trace.hpp"
#include "race_ai/probe/platform.hpp"
#include "script_watch.hpp"

#include <sys/mman.h>
#include <sys/uio.h>
#include <unistd.h>

#include <csetjmp>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <map>
#include <string>

namespace {

using namespace race_ai::probe;

// Stands for the game's image. Hooks need code within 2 GB of it.
constexpr std::uintptr_t kImage = 0x140000000u;
constexpr std::uintptr_t kNear = 0x150000000u;
std::uint8_t* g_image = nullptr;
int g_frees = 0;
int g_busy = 0;

thread_local sigjmp_buf g_recovery;
void OnFault(int) { siglongjmp(g_recovery, 1); }

std::map<std::uint64_t, pengvin_native_watch_desc_t> g_watched;
std::uint64_t g_refused_hash = 0;
std::uint8_t g_tls[0x2000] = {};

void FillHost(pengvin_host_api_t* host) {
  host->memory.read = [](std::uintptr_t at, std::uint8_t* out, std::size_t n) {
    iovec to{out, n};
    iovec from{reinterpret_cast<void*>(at), n};
    return process_vm_readv(getpid(), &to, 1, &from, 1, 0) ==
           static_cast<ssize_t>(n);
  };
  host->memory.write = [](std::uintptr_t at, const std::uint8_t* data,
                          std::size_t n) {
    iovec from{const_cast<std::uint8_t*>(data), n};
    iovec to{reinterpret_cast<void*>(at), n};
    return process_vm_writev(getpid(), &from, 1, &to, 1, 0) ==
           static_cast<ssize_t>(n);
  };
  host->memory.win32_tid = []() -> std::uint32_t { return 0; };
  host->memory.title_tls_block = [] {
    return reinterpret_cast<std::uintptr_t>(g_tls);
  };
  host->memory_ext.run_guarded = [](std::uintptr_t, pengvin_guarded_fn run,
                                    std::uintptr_t arg, std::uint32_t*,
                                    std::uintptr_t*) {
    if (sigsetjmp(g_recovery, 1) != 0) return false;
    run(arg);
    return true;
  };
  host->regions.query = [](std::uintptr_t, std::uintptr_t at,
                           pengvin_memory_region_t* out) {
    out->base = at & ~std::uintptr_t{0xfff};
    out->region_size = 0x1000;
    out->state = PENGVIN_MEM_COMMIT;
    out->protect = 4;
    return true;
  };
  host->code.near_alloc = [](std::uintptr_t, std::size_t n, std::uint32_t) {
    return reinterpret_cast<std::uintptr_t>(
        mmap(reinterpret_cast<void*>(kNear), n, PROT_READ | PROT_WRITE,
             MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
  };
  host->code.near_protect = [](std::uintptr_t, std::uintptr_t at,
                               std::size_t n, std::uint32_t) {
    return mprotect(reinterpret_cast<void*>(at), n, PROT_READ | PROT_EXEC) ==
           0;
  };
  host->code.near_free = [](std::uintptr_t, std::uintptr_t at) {
    ++g_frees;
    return munmap(reinterpret_cast<void*>(at), 0x1000) == 0;
  };
  host->code.patch_paused = [](std::uintptr_t, const pengvin_code_patch_t* patch,
                               std::size_t, std::uint32_t) -> std::uint32_t {
    if (g_busy > 0) {
      --g_busy;
      return PENGVIN_CODE_BUSY;
    }
    void* at = reinterpret_cast<void*>(patch->addr);
    if (std::memcmp(at, patch->expected, patch->len) != 0) {
      return PENGVIN_CODE_MISMATCH;
    }
    std::memcpy(at, patch->bytes, patch->len);
    return 0;
  };
  host->native_watch.watch =
      [](std::uintptr_t, const pengvin_native_watch_desc_t* request)
      -> std::uint64_t {
    if (request->size != sizeof(*request) || request->hash == g_refused_hash) {
      return 0;
    }
    g_watched[request->hash] = *request;
    return request->hash;
  };
  host->native_watch.unwatch = [](std::uintptr_t, std::uint64_t handle) {
    return g_watched.erase(handle) == 1;
  };
}

int g_hits = 0;
void* g_first = nullptr;
std::uint64_t g_r8 = 0;
void OnEntry(void*, void* first, void*) {
  ++g_hits;
  g_first = first;
}
void OnFloats(void*, void*, void*, const float*,
              const OriginalEntryState* state) noexcept {
  g_r8 = state->r8;
}

void TestDetour() {
  // lea rax, [rcx+rdx]; nop; ret
  const std::uint8_t code[] = {0x48, 0x8d, 0x04, 0x11, 0x0f,
                               0x1f, 0x40, 0x00, 0xc3};
  std::memcpy(g_image, code, sizeof(code));
  using Function = std::uint64_t(RACE_AI_WIN64_ABI*)(
      std::uint64_t, std::uint64_t, std::uint64_t);
  const auto call = reinterpret_cast<Function>(g_image);

  InlineDetour detour;
  std::string error;
  const std::uint8_t other[8] = {};
  CHECK(!detour.Install(g_image, other, 8, 8, &OnEntry, &error));
  CHECK(!detour.installed() && call(2, 3, 9) == 5 && g_hits == 0);

  // As while the game starts.
  g_busy = 3;
  CHECK(detour.Install(g_image, code, 8, 8, &OnEntry, &OnFloats, &error));
  CHECK(call(2, 3, 77) == 5);
  CHECK(g_hits == 1 && g_first == reinterpret_cast<void*>(2) && g_r8 == 77);

  // Someone else changed our jump: it has to stay.
  const std::uint8_t mine = g_image[6];
  g_image[6] = 0x90;
  CHECK(!detour.Restore(&error) && detour.installed());
  g_image[6] = mine;

  CHECK(detour.Restore(&error));
  CHECK(std::memcmp(g_image, code, sizeof(code)) == 0 && g_frees == 1);
  CHECK(call(2, 3, 0) == 5 && g_hits == 1);
}

void* g_handler_context = nullptr;
void* g_tap_context = nullptr;
void* g_tap_handler = nullptr;
void RACE_AI_WIN64_ABI Handler(void* context) { g_handler_context = context; }
void OnTap(void* context, void* handler) noexcept {
  g_tap_context = context;
  g_tap_handler = handler;
}

// Only used on Windows, but the code it writes is the same everywhere.
void TestInterpreterTap() {
  // push r15; sub rsp, 0x100; mov r15, rcx
  const std::uint8_t before[] = {0x41, 0x57, 0x48, 0x81, 0xec, 0x00,
                                 0x01, 0x00, 0x00, 0x49, 0x89, 0xcf};
  // lea rcx, [rsp+0xa8]; vzeroupper; call r15
  const std::uint8_t site_code[] = {0x48, 0x8d, 0x8c, 0x24, 0xa8, 0x00, 0x00,
                                    0x00, 0xc5, 0xf8, 0x77, 0x41, 0xff, 0xd7};
  // add rsp, 0x100; pop r15; ret
  const std::uint8_t after[] = {0x48, 0x81, 0xc4, 0x00, 0x01,
                                0x00, 0x00, 0x41, 0x5f, 0xc3};
  std::uint8_t* start = g_image + 0x100;
  std::uint8_t* site = start + sizeof(before);
  std::memcpy(start, before, sizeof(before));
  std::memcpy(site, site_code, sizeof(site_code));
  std::memcpy(site + sizeof(site_code), after, sizeof(after));

  InterpreterTap tap;
  std::string error;
  CHECK(tap.Install(reinterpret_cast<std::uint64_t>(site), site_code,
                    sizeof(site_code), &OnTap, &error));
  void* handler = reinterpret_cast<void*>(&Handler);
  reinterpret_cast<void(RACE_AI_WIN64_ABI*)(void*)>(start)(handler);
  CHECK(g_handler_context != nullptr && g_tap_context == g_handler_context);
  CHECK(g_tap_handler == handler);
  CHECK(tap.Restore(&error));
  CHECK(std::memcmp(site, site_code, sizeof(site_code)) == 0);
}

NativeTrace g_trace;
const void* g_script_thread = nullptr;
void OnNative(const void* thread, void* context, void* handler) noexcept {
  g_script_thread = thread;
  g_trace.SetCurrentScript(thread != nullptr ? 0x1234u : 0u, 1);
  g_trace.Observe(context, handler);
}

// A script calls a native: PengVIn runs the watch, if there is one.
void Call(std::uint64_t hash, std::uint64_t argument, std::uint64_t result0,
          std::uint64_t result1) {
  const auto found = g_watched.find(hash);
  if (found == g_watched.end()) return;
  const std::uint64_t args[2] = {0, argument};
  const std::uint64_t results[2] = {result0, result1};
  found->second.post(found->second.user, hash, args, 2, results);
}

std::uint64_t Floats(float a, float b) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &a, 4);
  std::memcpy(reinterpret_cast<char*>(&bits) + 4, &b, 4);
  return bits;
}

// Without these natives nobody on the road knows where the player is.
void TestScriptWatch() {
  constexpr std::uint64_t kPlayerPedId = 0x6471F11FF69D8A77ull;
  constexpr std::uint64_t kVehicleInUse = 0xE5D157829F6B52FEull;
  constexpr std::uint64_t kCoords = 0x6C660BB25792A0F9ull;
  constexpr std::uint64_t kVelocity = 0x27306B56B7FA2D4Eull;
  constexpr std::uint64_t kBlip = 0x09692FFDAAB262ACull;
  constexpr std::uint64_t kPed = 7;
  constexpr std::uint64_t kCar = 9;

  // The places PengVIn uses itself are neither compared nor changed.
  CHECK(script_watch::MatchesBuild(0));
  std::string text;
  CHECK(!script_watch::WatchTicks(kImage, nullptr, &text));

  const void* thread = g_image;
  std::memcpy(g_tls + 0x1478, &thread, sizeof(thread));
  CHECK(g_trace.Configure(kImage, NativeTrace::Keep{false, false}));
  CHECK(script_watch::WatchNatives(kImage, false, &OnNative, &text));
  CHECK(text == "via=native_watch natives=5" && g_watched.size() == 5);
  CHECK(g_watched.count(kBlip) == 1);

  Call(kPlayerPedId, 0, 0, kPed);
  Call(kVehicleInUse, kPed, 0, kCar);
  Call(kCoords, kCar, Floats(100.0f, 200.0f), 0);
  Call(kVelocity, kCar, Floats(30.0f, 0.0f), 0);
  CHECK(g_script_thread == thread);
  race_ai::core::PlayerVehicleState player;
  const double hz = static_cast<double>(platform::CalibrateTscHz());
  CHECK(g_trace.player().At(static_cast<std::uint64_t>(__rdtsc()), hz,
                            &player));
  CHECK(player.x >= 100.0 && player.x < 111.0 && player.y == 200.0);

  CHECK(script_watch::Stop(&text) && g_watched.empty());

  CHECK(script_watch::WatchNatives(kImage, true, &OnNative, &text));
  CHECK(g_watched.size() == 38);
  g_watched.clear();  // PengVIn ends them before it stops a mod.
  CHECK(script_watch::Stop(&text));

  g_refused_hash = kCoords;
  CHECK(!script_watch::WatchNatives(kImage, false, &OnNative, &text));
  CHECK(text == "PengVIn refused to watch GET_ENTITY_COORDS");
  CHECK(g_watched.size() == 4);
  CHECK(script_watch::Stop(&text) && g_watched.empty());
}

void TestMemory() {
  std::uint32_t value = 5;
  const auto at = reinterpret_cast<std::uint64_t>(&value);
  CHECK(platform::AtomicOr32(at, 8) && value == 13);
  CHECK(platform::AtomicAnd32(at, ~1u) && value == 12);
  CHECK(!platform::AtomicCas32(at, 5, 1) && value == 12);
  CHECK(platform::AtomicCas32(at, 12, 1) && value == 1);
  CHECK(platform::AtomicStore32(at, 0) && value == 0);
  CHECK(!platform::AtomicOr32(0x10000, 1));
  CHECK(platform::DataRegionContains(0x20000f00, 0x100, true));
  CHECK(!platform::DataRegionContains(0x20000f00, 0x101, true));
}

void TestFiles(pengvin_host_api_t* host) {
  namespace fs = std::filesystem;
  char pattern[] = "/tmp/formula_gta_test_XXXXXX";
  CHECK(mkdtemp(pattern) != nullptr);
  const fs::path folder = pattern;
  using Read = platform::BoundedReadResult;
  std::string text;
  CHECK(platform::WriteFileAtomic(folder / "a", "hey", 3));
  CHECK(platform::ReadFileBounded(folder / "a", 3, &text) == Read::kOk);
  CHECK(text == "hey");
  CHECK(platform::ReadFileBounded(folder / "a", 2, &text) == Read::kError);
  CHECK(platform::ReadFileBounded(folder / "b", 2, &text) == Read::kMissing);

  // A read-only package, as from a Nix store, still gives a writable folder.
  const std::string package = folder / "mod";
  const std::string data = folder / "data";
  const fs::path tracks = fs::path(package) / "race_ai" / "tracks";
  fs::create_directories(tracks);
  CHECK(platform::WriteFileAtomic(tracks / "t.json", "1", 1));
  fs::permissions(tracks / "t.json", fs::perms(0444));
  fs::permissions(tracks, fs::perms(0555));
  host->mod_dir = pengvin::Utf8(package);
  host->data_dir = pengvin::Utf8(data);
  platform::PrepareDataDirectory(nullptr);
  const fs::path copied = fs::path(data) / "tracks" / "t.json";
  CHECK(platform::FileExists(copied));
  CHECK((fs::status(copied).permissions() & fs::perms::owner_write) !=
        fs::perms::none);
  CHECK(platform::WriteFileAtomic(fs::path(data) / "tracks" / "new", "1", 1));
  fs::permissions(tracks, fs::perms(0755));
  fs::remove_all(folder);
}

}  // namespace

int main() {
  std::signal(SIGSEGV, &OnFault);
  g_image = static_cast<std::uint8_t*>(
      mmap(reinterpret_cast<void*>(kImage), 0x2000,
           PROT_READ | PROT_WRITE | PROT_EXEC,
           MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0));
  CHECK(g_image != MAP_FAILED);
  static pengvin_host_api_t host{};
  FillHost(&host);
  pengvin::SetHost(&host);

  TestDetour();
  TestInterpreterTap();
  TestScriptWatch();
  TestMemory();
  TestFiles(&host);
  return 0;
}

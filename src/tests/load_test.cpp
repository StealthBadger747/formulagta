// The finished race_ai.so, loaded the way PengVIn does but without a game.
#include "check.hpp"
#include "pengvin_mod.h"

#include <dlfcn.h>

#include <cstddef>
#include <cstdint>
#include <string>

namespace {

std::string g_logged;

void Log(std::uintptr_t, pengvin_log_level_t, pengvin_utf8_t text) {
  g_logged.append(reinterpret_cast<const char*>(text.data), text.len);
}

}  // namespace

int main(int argc, char** argv) {
  CHECK(argc == 2);
  void* library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
  if (library == nullptr) std::printf("%s\n", dlerror());
  CHECK(library != nullptr);
  const auto entry = reinterpret_cast<pengvin_mod_entry_fn>(
      dlsym(library, "pengvin_mod_entry"));
  CHECK(entry != nullptr);

  static pengvin_host_api_t host{};
  host.abi_version = PENGVIN_MOD_ABI_VERSION;
  host.log = &Log;
  host.memory.read = [](std::uintptr_t, std::uint8_t*, std::size_t) {
    return false;
  };
  pengvin_mod_callbacks_t callbacks{};
  callbacks.size = sizeof(callbacks);

  // A PengVIn from before native_watch.
  host.size = offsetof(pengvin_host_api_t, native_watch);
  CHECK(!entry(&host, &callbacks));
  CHECK(g_logged.empty());

  // The whole text has to arrive, not its first 7 characters.
  host.size = sizeof(host);
  CHECK(!entry(&host, &callbacks));
  CHECK(g_logged == "not started: the game is not build 1.0.2.1");
  CHECK(callbacks.tick == nullptr && callbacks.shutdown == nullptr);
  return 0;
}

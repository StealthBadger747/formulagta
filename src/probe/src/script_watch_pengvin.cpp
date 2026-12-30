#include "script_watch.hpp"

#include "pengvin_host.hpp"
#include "race_ai/probe/native_trace.hpp"
#include "race_ai/probe/platform.hpp"

#include <atomic>
#include <cstddef>
#include <iterator>
#include <vector>

namespace race_ai::probe::script_watch {
namespace {

struct Native {
  std::uint64_t hash;
  std::uint64_t rva;
  const char* name;
};

// Racing needs all of these: courses are learned from the first, and the
// player's car is followed with the others.
constexpr Native kNeeded[] = {
    {0x09692FFDAAB262ACull, 0x044BBFE0u, "BLIP_ADD_FOR_COORDS"},
    {0x6C660BB25792A0F9ull, 0x03C09D00u, "GET_ENTITY_COORDS"},
    {0x27306B56B7FA2D4Eull, 0x03C0AAB0u, "GET_ENTITY_VELOCITY"},
    {0xE5D157829F6B52FEull, 0x04BF5050u, "GET_VEHICLE_PED_IS_USING"},
    {0x6471F11FF69D8A77ull, 0x04504480u, "PLAYER_PED_ID"},
};
// The others NativeTrace knows by name.
constexpr Native kForLogs[] = {
    {0xFDDB022B453E91ADull, 0x04A8C830u, "_RACE_CLEAR_GLOBAL_RUBBER_BANDING"},
    {0xF79B7B595908D70Bull, 0x04A8C870u, "_RACE_SET_GLOBAL_RUBBER_BANDING"},
    {0xFC851E041F21E0DAull, 0x04A910E0u, "_SET_RUBBER_BANDING_PARAMS"},
    {0xCFC712C3B62452DBull, 0x04A8FAA0u, "_SET_GLOBAL_RACE_MODE"},
    {0xFBD03A3C4E6A0057ull, 0x04BD6770u, "SET_DRIVER_ABILITY"},
    {0x35EFB1C358CE09F7ull, 0x04BD6800u, "SET_DRIVER_AGGRESSIVENESS"},
    {0xF15B4D68212A50A5ull, 0x04BD6890u, "SET_DRIVER_RACING_MODIFIER"},
    {0x5024FE6DF99FBFD5ull, 0x04BD8610u, "_SET_PED_COLLISION_AVOIDANCE_RADIUS"},
    {0x9A6288581D5D55D0ull, 0x044C9120u, "TASK_VEHICLE_DRIVE_TO_COORD"},
    {0x04EFA25D0FEF70FEull, 0x044C9090u, "_TASK_VEHICLE_DRIVE_TO_COORD_2"},
    {0xEBCABA7C80DBE5F2ull, 0x044C9250u, "TASK_VEHICLE_DRIVE_TO_DESTINATION"},
    {0x2C331D45C6EF8C46ull, 0x044C91C0u, "_TASK_VEHICLE_DRIVE_TO_DESTINATION_2"},
    {0xE17418369ADB5767ull, 0x044C9310u, "_TASK_VEHICLE_DRIVE_TO_POINT_2"},
    {0x69A0F5D6F7600D04ull, 0x044C9390u, "TASK_VEHICLE_DRIVE_STRAIGHT_TO_POINT"},
    {0x827750982531E41Cull, 0x044C2DB0u, "SET_DRIVE_TASK_DRIVING_STYLE"},
    {0x82CE26F7A3647B42ull, 0x044C2D50u, "SET_DRIVE_TASK_CRUISE_SPEED"},
    {0x460F48B9BFB5A556ull, 0x044C2E30u, "SET_DRIVE_TASK_MAX_CRUISE_SPEED"},
    {0x15C345EFBC2ED6F4ull, 0x044BC1C0u, "BLIP_ADD_FOR_RADIUS"},
    {0x1DC2B631B0098B0Aull, 0x044C28C0u, "SET_BLIP_COORDS"},
    {0xDF17B6D96DBA3049ull, 0x044646E0u, "_STAT_RACE_FINISHED"},
    {0xE62D59A309DD7787ull, 0x04464740u, "_STAT_RECORD_VEHICLE_RACE_RESULT"},
    {0x91D0AAF83DCF226Aull, 0x03C09ED0u, "GET_ENTITY_HEADING"},
    {0x5ACC207E04945AEFull, 0x03C0A900u, "GET_ENTITY_SPEED"},
    {0xAE9F3C41A9C67419ull, 0x03C0AA40u, "GET_ENTITY_UPRIGHT_VALUE"},
    {0x38B06F0020E78AE1ull, 0x03C0D360u, "HAS_ENTITY_COLLIDED_WITH_ANYTHING"},
    {0xB3F771DE11164B26ull, 0x03C09C30u, "_GET_ENTITY_COLLIDING_ENTITY"},
    {0x9DDC7D7B92A7E980ull, 0x03C08FF0u, "_GET_COLLISION_INTENSITY"},
    {0xBC4DDF7E6F240053ull, 0x04A865D0u, "GET_VEHICLE_ENGINE_HEALTH"},
    {0x81CC3E91BDEEC47Aull, 0x04A86150u, "GET_VEHICLE_BODY_HEALTH"},
    {0x6EAD60F401AD0CBBull, 0x04A866B0u, "GET_VEHICLE_ESTIMATED_MAX_SPEED"},
    {0x44C7D18B3358FD04ull, 0x04A87160u, "_GET_VEHICLE_STEERING_ANGLE"},
    {0x44D7211106D733B8ull, 0x04A97BB0u, "_GET_VEHICLE_WHEEL_TRACTION"},
    {0x6DEF2C9A2589560Cull, 0x03C0A460u, "GET_ENTITY_MODEL"},
};

// Where the game keeps the running script's thread, in its thread-local block.
constexpr std::uint64_t kTlsScriptThread = 0x1478u;

std::atomic<NativeObserver> g_observer{nullptr};
// Only the worker uses these.
std::vector<std::uint64_t> g_watches;

void OnNative(std::uintptr_t handler, std::uint64_t, const std::uint64_t* args,
              std::uint32_t argc, const std::uint64_t* results) noexcept {
  std::uint64_t thread = 0;
  const std::uint64_t block = pengvin::Host()->memory.title_tls_block();
  if (block != 0) {
    platform::CopyGuarded(block + kTlsScriptThread, &thread, sizeof(thread));
  }
  NativeCallContext context{args, results, static_cast<std::int32_t>(argc), 0};
  g_observer.load(std::memory_order_acquire)(
      reinterpret_cast<const void*>(thread), &context,
      reinterpret_cast<void*>(handler));
}

bool Watch(std::uint64_t game_base, const Native& native) {
  const pengvin_native_watch_api_t& api = pengvin::Host()->native_watch;
  pengvin_native_watch_desc_t request{};
  request.size = sizeof(request);
  request.hash = native.hash;
  request.post = &OnNative;
  request.user = game_base + native.rva;
  const std::uint64_t handle = api.watch(api.ctx, &request);
  if (handle == 0) return false;
  g_watches.push_back(handle);
  return true;
}

}  // namespace

// Nothing of the game is changed here, and PengVIn may already have changed the
// places the Windows build hooks.
bool MatchesBuild(std::uint64_t) noexcept { return true; }

bool WatchTicks(std::uint64_t, TickObserver, std::string* text) {
  *text = "not used on PengVIn";
  return false;
}

bool WatchNatives(std::uint64_t game_base, bool for_logs,
                  NativeObserver observer, std::string* text) {
  g_observer.store(observer, std::memory_order_release);
  g_watches.reserve(std::size(kNeeded) + std::size(kForLogs));
  std::string refused;
  for (const Native& native : kNeeded) {
    if (!Watch(game_base, native)) refused += std::string(" ") + native.name;
  }
  if (for_logs) {
    for (const Native& native : kForLogs) {
      if (!Watch(game_base, native)) refused += std::string(" ") + native.name;
    }
  }
  if (!refused.empty()) {
    *text = "PengVIn refused to watch" + refused;
    return false;
  }
  *text = "via=native_watch natives=" + std::to_string(g_watches.size());
  return true;
}

bool Stop(std::string*) {
  // PengVIn ends the watches itself before it asks the mod to stop, and then
  // no longer knows the handles. Either way no observer runs after this.
  const pengvin_native_watch_api_t& api = pengvin::Host()->native_watch;
  for (const std::uint64_t handle : g_watches) api.unwatch(api.ctx, handle);
  g_watches.clear();
  return true;
}

std::uint32_t TicksInFlight() noexcept { return 0; }
std::uint32_t NativesInFlight() noexcept { return 0; }

}  // namespace race_ai::probe::script_watch

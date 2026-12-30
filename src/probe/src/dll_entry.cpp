#include "plugin.hpp"

#include <windows.h>

namespace {

DWORD WINAPI WorkerMain(void* module) {
  Sleep(250);  // Let DllMain return before touching files.
  return static_cast<DWORD>(race_ai::probe::RunMod(module));
}

}  // namespace

extern "C" __declspec(dllexport) void RaceAI_Stop(void) {
  race_ai::probe::RequestStop();
}

extern "C" __declspec(dllexport) const char* RaceAI_ProbeVersion(void) {
  return RACE_AI_PROBE_VERSION;
}

BOOL WINAPI DllMain(HMODULE module, DWORD reason, LPVOID) {
  if (reason == DLL_PROCESS_ATTACH) {
    DisableThreadLibraryCalls(module);
    const HANDLE worker =
        CreateThread(nullptr, 0, &WorkerMain, module, 0, nullptr);
    if (worker != nullptr) CloseHandle(worker);
  }
  return TRUE;
}

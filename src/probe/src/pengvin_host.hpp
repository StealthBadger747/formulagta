#pragma once

#include "pengvin_mod.h"

#include <cstdint>
#include <string_view>

// PengVIn's API, for the *_pengvin.cpp files only.
namespace race_ai::probe::pengvin {

// Set before anything else of the mod runs and never cleared afterwards, since
// threads may still be asking for it. Null only before that.
void SetHost(const pengvin_host_api_t* host) noexcept;
const pengvin_host_api_t* Host() noexcept;

// PENGVIN_UTF8_LIT is for literals only: given a pointer it takes the size of
// the pointer for the length of the text.
inline pengvin_utf8_t Utf8(std::string_view text) noexcept {
  return {reinterpret_cast<const std::uint8_t*>(text.data()), text.size()};
}

}  // namespace race_ai::probe::pengvin

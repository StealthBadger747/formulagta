#include "max_sound.hpp"

#include "pengvin_host.hpp"

#include <string>

using race_ai::probe::pengvin::Host;

bool MaxSound::Begin(const std::filesystem::path& file) {
  const pengvin_audio_api_t& audio = Host()->audio;
  const std::string path = file.string();
  return audio.clip_play_file(audio.ctx, 0,
                              race_ai::probe::pengvin::Utf8(path), 1.0f);
}

void MaxSound::End() { Host()->audio.clip_stop(Host()->audio.ctx, 0); }

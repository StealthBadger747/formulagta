#include "max_sound.hpp"

#include "race_ai/probe/platform.hpp"

#include <algorithm>
#include <cstring>

namespace platform = race_ai::probe::platform;

#if RACE_AI_WINDOWS
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mmsystem.h>
#include <wrl/client.h>

namespace {

using Microsoft::WRL::ComPtr;

// Media Foundation, looked up when needed: some editions of Windows lack it,
// and the mod must load there all the same.
struct Decoder {
  decltype(&MFStartup) start = nullptr;
  decltype(&MFShutdown) stop = nullptr;
  decltype(&MFCreateMediaType) type = nullptr;
  decltype(&MFCreateSourceReaderFromURL) open = nullptr;

  bool Load() {
    const HMODULE platform = LoadLibraryExW(L"mfplat.dll", nullptr,
                                            LOAD_LIBRARY_SEARCH_SYSTEM32);
    const HMODULE reader = LoadLibraryExW(L"mfreadwrite.dll", nullptr,
                                          LOAD_LIBRARY_SEARCH_SYSTEM32);
    if (platform == nullptr || reader == nullptr) return false;
    start = reinterpret_cast<decltype(start)>(
        GetProcAddress(platform, "MFStartup"));
    stop = reinterpret_cast<decltype(stop)>(
        GetProcAddress(platform, "MFShutdown"));
    type = reinterpret_cast<decltype(type)>(
        GetProcAddress(platform, "MFCreateMediaType"));
    open = reinterpret_cast<decltype(open)>(
        GetProcAddress(reader, "MFCreateSourceReaderFromURL"));
    return start != nullptr && stop != nullptr && type != nullptr &&
           open != nullptr;
  }
};

constexpr DWORD kAudio =
    static_cast<DWORD>(MF_SOURCE_READER_FIRST_AUDIO_STREAM);

bool ReadPcm(const Decoder& decoder, const std::wstring& file,
             std::vector<std::uint8_t>* wav) {
  ComPtr<IMFSourceReader> reader;
  if (FAILED(decoder.open(file.c_str(), nullptr, &reader))) return false;
  ComPtr<IMFMediaType> wanted;
  if (FAILED(decoder.type(&wanted)) ||
      FAILED(wanted->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Audio)) ||
      FAILED(wanted->SetGUID(MF_MT_SUBTYPE, MFAudioFormat_PCM)) ||
      FAILED(wanted->SetUINT32(MF_MT_AUDIO_BITS_PER_SAMPLE, 16)) ||
      FAILED(reader->SetCurrentMediaType(kAudio, nullptr, wanted.Get()))) {
    return false;
  }
  ComPtr<IMFMediaType> got;
  UINT32 channels = 0;
  UINT32 rate = 0;
  UINT32 bits = 0;
  if (FAILED(reader->GetCurrentMediaType(kAudio, &got)) ||
      FAILED(got->GetUINT32(MF_MT_AUDIO_NUM_CHANNELS, &channels)) ||
      FAILED(got->GetUINT32(MF_MT_AUDIO_SAMPLES_PER_SECOND, &rate)) ||
      FAILED(got->GetUINT32(MF_MT_AUDIO_BITS_PER_SAMPLE, &bits)) ||
      channels == 0 || channels > 8 || rate < 8000 || rate > 192000 ||
      bits != 16) {
    return false;
  }
  constexpr std::size_t kHeader = 44;
  const std::size_t most =
      kHeader + std::size_t{30} * rate * channels * sizeof(std::int16_t);
  wav->assign(kHeader, 0);
  while (wav->size() < most) {
    DWORD flags = 0;
    ComPtr<IMFSample> sample;
    if (FAILED(reader->ReadSample(kAudio, 0, nullptr, &flags, nullptr,
                                  &sample))) {
      return false;
    }
    if (sample != nullptr) {
      ComPtr<IMFMediaBuffer> buffer;
      BYTE* data = nullptr;
      DWORD length = 0;
      if (FAILED(sample->ConvertToContiguousBuffer(&buffer)) ||
          FAILED(buffer->Lock(&data, nullptr, &length))) {
        return false;
      }
      wav->insert(wav->end(), data, data + length);
      buffer->Unlock();
    }
    if ((flags & (MF_SOURCE_READERF_ENDOFSTREAM | MF_SOURCE_READERF_ERROR)) !=
        0) {
      break;
    }
  }
  wav->resize(std::min(wav->size(), most));
  if (wav->size() == kHeader) return false;
  std::uint8_t* head = wav->data();
  const auto put = [head](std::size_t at, std::uint32_t value,
                          std::size_t bytes) {
    std::memcpy(head + at, &value, bytes);
  };
  const std::uint32_t data_bytes =
      static_cast<std::uint32_t>(wav->size() - kHeader);
  std::memcpy(head, "RIFF", 4);
  put(4, data_bytes + 36, 4);
  std::memcpy(head + 8, "WAVEfmt ", 8);
  put(16, 16, 4);
  put(20, WAVE_FORMAT_PCM, 2);
  put(22, channels, 2);
  put(24, rate, 4);
  put(28, rate * channels * 2, 4);
  put(32, channels * 2, 2);
  put(34, 16, 2);
  std::memcpy(head + 36, "data", 4);
  put(40, data_bytes, 4);
  return true;
}

}  // namespace

std::filesystem::path MaxSound::Find(const std::filesystem::path& folder) {
  for (const wchar_t* name :
       {L"verstappen.mp3", L"verstappen.m4a", L"verstappen.wav"}) {
    const std::filesystem::path path = folder / name;
    const DWORD kind = GetFileAttributesW(path.c_str());
    if (kind != INVALID_FILE_ATTRIBUTES &&
        (kind & FILE_ATTRIBUTE_DIRECTORY) == 0) {
      return path;
    }
  }
  return {};
}

bool MaxSound::Decode(const std::filesystem::path& file,
                      std::vector<std::uint8_t>* wav) {
  Decoder decoder;
  if (!decoder.Load()) return false;
  const HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
  bool ok = false;
  if (SUCCEEDED(decoder.start(MF_VERSION, MFSTARTUP_LITE))) {
    ok = ReadPcm(decoder, file.wstring(), wav);
    decoder.stop();
  }
  if (SUCCEEDED(com)) CoUninitialize();
  return ok;
}

void MaxSound::Play(const std::filesystem::path& folder) {
  Stop();
  try {
    thread_ = std::thread([this, folder] {
      try {
        const std::filesystem::path file = Find(folder);
        if (file.empty() || !Decode(file, &wav_)) return;
        took_ = PlaySoundW(reinterpret_cast<const wchar_t*>(wav_.data()),
                           nullptr,
                           SND_MEMORY | SND_ASYNC | SND_NODEFAULT) != FALSE;
      } catch (...) {
        // No sound, then.
      }
    });
  } catch (...) {
    // No sound, then.
  }
}

void MaxSound::Stop() {
  if (!Took() && wav_.empty()) return;
  PlaySoundW(nullptr, nullptr, 0);
  took_ = false;
  wav_.clear();
}

#else

std::filesystem::path MaxSound::Find(const std::filesystem::path& folder) {
  for (const char* name :
       {"verstappen.mp3", "verstappen.m4a", "verstappen.wav"}) {
    const std::filesystem::path path = folder / name;
    if (platform::FileExists(path)) return path;
  }
  return {};
}

bool MaxSound::Decode(const std::filesystem::path&,
                      std::vector<std::uint8_t>*) {
  return false;
}

void MaxSound::Play(const std::filesystem::path& folder) {
  Stop();
  try {
    thread_ = std::thread([this, folder] {
      try {
        const std::filesystem::path file = Find(folder);
        const pengvin_host_api_t* host = platform::Host();
        if (file.empty() || host == nullptr ||
            host->audio.clip_play_file == nullptr) {
          return;
        }
        const std::string text = file.string();
        const pengvin_utf8_t path{
            reinterpret_cast<const std::uint8_t*>(text.data()), text.size()};
        took_ = host->audio.clip_play_file(host->audio.ctx, 0, path, 1.0f);
      } catch (...) {
        // No sound, then.
      }
    });
  } catch (...) {
    // No sound, then.
  }
}

void MaxSound::Stop() {
  if (!thread_.joinable() && !took_) return;
  if (thread_.joinable()) thread_.join();
  const pengvin_host_api_t* host = platform::Host();
  if (host != nullptr && host->audio.clip_stop != nullptr) {
    host->audio.clip_stop(host->audio.ctx, 0);
  }
  took_ = false;
  wav_.clear();
}

#endif

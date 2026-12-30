#include "report_zip.hpp"

#include <algorithm>
#include <array>
#include <ctime>
#include <fstream>
#include <system_error>

namespace race_ai::report {
namespace {

constexpr std::size_t kPiece = 1024u * 1024u;
constexpr int kHashBits = 15;
constexpr std::size_t kWindow = 32768;
constexpr std::size_t kLongest = 258;
constexpr int kLooks = 24;

constexpr std::array<std::uint16_t, 29> kLengthBase{
    3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
    31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
constexpr std::array<std::uint8_t, 29> kLengthExtra{
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
    2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
constexpr std::array<std::uint16_t, 30> kReachBase{
    1,   2,   3,   4,   5,   7,    9,    13,   17,   25,
    33,  49,  65,  97,  129, 193,  257,  385,  513,  769,
    1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
constexpr std::array<std::uint8_t, 30> kReachExtra{
    0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
    6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

std::uint32_t Reversed(std::uint32_t code, int bits) {
  std::uint32_t result = 0;
  for (int i = 0; i < bits; ++i) result |= ((code >> i) & 1u) << (bits - 1 - i);
  return result;
}

struct Code {
  std::uint32_t bits = 0;
  int count = 0;
};

// The fixed codes of the format, ready to be sent low bit first.
Code SymbolCode(int symbol) {
  const auto at = static_cast<std::uint32_t>(symbol);
  if (symbol < 144) return {Reversed(0x30u + at, 8), 8};
  if (symbol < 256) return {Reversed(0x190u + at - 144u, 9), 9};
  if (symbol < 280) return {Reversed(at - 256u, 7), 7};
  return {Reversed(0xC0u + at - 280u, 8), 8};
}

template <std::size_t N>
std::size_t Slot(const std::array<std::uint16_t, N>& base, std::size_t value) {
  return static_cast<std::size_t>(
             std::upper_bound(base.begin(), base.end(), value) - base.begin()) -
         1;
}

void Put16(std::string* out, std::uint32_t value) {
  out->push_back(static_cast<char>(value & 0xFFu));
  out->push_back(static_cast<char>((value >> 8) & 0xFFu));
}

void Put32(std::string* out, std::uint32_t value) {
  Put16(out, value & 0xFFFFu);
  Put16(out, value >> 16);
}

struct Packed {
  std::string name;
  std::uint32_t crc = 0;
  std::uint32_t size = 0;
  std::uint32_t packed = 0;
  std::uint32_t at = 0;
};

// What the header in front of a file and its line in the list share.
std::string Facts(const Packed& file, std::uint32_t time, std::uint32_t date) {
  std::string out;
  Put16(&out, 20);  // needs version 2.0
  Put16(&out, 0);
  Put16(&out, 8);  // deflate
  Put16(&out, time);
  Put16(&out, date);
  Put32(&out, file.crc);
  Put32(&out, file.packed);
  Put32(&out, file.size);
  Put16(&out, static_cast<std::uint32_t>(file.name.size()));
  Put16(&out, 0);
  return out;
}

}  // namespace

std::uint32_t Crc32(const std::uint8_t* data, std::size_t size,
                    std::uint32_t crc) {
  static const std::array<std::uint32_t, 256> kTable = [] {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t i = 0; i < 256; ++i) {
      std::uint32_t value = i;
      for (int bit = 0; bit < 8; ++bit) {
        value = (value & 1u) != 0 ? 0xEDB88320u ^ (value >> 1) : value >> 1;
      }
      table[i] = value;
    }
    return table;
  }();
  crc = ~crc;
  for (std::size_t i = 0; i < size; ++i) {
    crc = kTable[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
  }
  return ~crc;
}

void Deflater::Bits(std::uint32_t value, int count, std::string* out) {
  waiting_ |= static_cast<std::uint64_t>(value) << waiting_bits_;
  waiting_bits_ += count;
  while (waiting_bits_ >= 8) {
    out->push_back(static_cast<char>(waiting_ & 0xFFu));
    waiting_ >>= 8;
    waiting_bits_ -= 8;
  }
}

void Deflater::Block(const std::uint8_t* data, std::size_t size, bool last,
                     std::string* out) {
  head_.assign(std::size_t{1} << kHashBits, -1);
  before_.assign(kWindow, -1);
  const auto hash = [data](std::size_t at) {
    const std::uint32_t three = static_cast<std::uint32_t>(data[at]) |
                                static_cast<std::uint32_t>(data[at + 1]) << 8 |
                                static_cast<std::uint32_t>(data[at + 2]) << 16;
    return static_cast<std::size_t>((three * 0x9E3779B1u) >> (32 - kHashBits));
  };
  const auto remember = [&](std::size_t at) {
    if (at + 3 > size) return;
    std::int32_t& newest = head_[hash(at)];
    before_[at % kWindow] = newest;
    newest = static_cast<std::int32_t>(at);
  };
  const auto symbol = [&](int which) {
    const Code code = SymbolCode(which);
    Bits(code.bits, code.count, out);
  };
  Bits(last ? 1u : 0u, 1, out);
  Bits(1u, 2, out);  // the fixed codes
  std::size_t at = 0;
  while (at < size) {
    std::size_t best = 0;
    std::size_t reach = 0;
    if (at + 3 <= size) {
      const std::size_t most = std::min(kLongest, size - at);
      std::int32_t seen = head_[hash(at)];
      for (int look = 0; look < kLooks && seen >= 0; ++look) {
        const auto from = static_cast<std::size_t>(seen);
        if (from >= at || at - from > kWindow - 1) break;
        std::size_t same = 0;
        while (same < most && data[from + same] == data[at + same]) ++same;
        if (same > best) {
          best = same;
          reach = at - from;
          if (best == most) break;
        }
        const std::int32_t older = before_[from % kWindow];
        if (older >= seen) break;
        seen = older;
      }
    }
    if (best >= 3) {
      const std::size_t length = Slot(kLengthBase, best);
      symbol(257 + static_cast<int>(length));
      Bits(static_cast<std::uint32_t>(best - kLengthBase[length]),
           kLengthExtra[length], out);
      const std::size_t far = Slot(kReachBase, reach);
      Bits(Reversed(static_cast<std::uint32_t>(far), 5), 5, out);
      Bits(static_cast<std::uint32_t>(reach - kReachBase[far]),
           kReachExtra[far], out);
      for (std::size_t i = 0; i < best; ++i) remember(at + i);
      at += best;
    } else {
      symbol(data[at]);
      remember(at);
      ++at;
    }
  }
  symbol(256);
  if (last && waiting_bits_ > 0) Bits(0u, 8 - waiting_bits_, out);
}

bool WriteZip(const std::filesystem::path& path,
              const std::vector<ZipEntry>& entries, std::uint64_t* bytes) {
  std::filesystem::path partial = path;
  partial += ".tmp";
  std::error_code error;
  std::uint64_t written = 0;
  bool good = false;
  {
    std::ofstream zip(partial, std::ios::binary | std::ios::trunc);
    const std::time_t now = std::time(nullptr);
    std::tm when{};
#ifdef _WIN32
    gmtime_s(&when, &now);
#else
    gmtime_r(&now, &when);
#endif
    const auto time = static_cast<std::uint32_t>(
        when.tm_hour << 11 | when.tm_min << 5 | when.tm_sec / 2);
    const auto date = static_cast<std::uint32_t>(
        (when.tm_year - 80) << 9 | (when.tm_mon + 1) << 5 | when.tm_mday);
    std::vector<Packed> files;
    std::vector<char> piece(kPiece);
    for (const ZipEntry& entry : entries) {
      std::ifstream source;
      if (!entry.source.empty()) {
        source.open(entry.source, std::ios::binary);
        if (!source) continue;
      }
      Packed file;
      file.name = entry.name;
      file.at = static_cast<std::uint32_t>(written);
      // Written again once the sizes are known.
      std::string header = "PK\x03\x04" + Facts(file, time, date) + file.name;
      zip.write(header.data(), static_cast<std::streamsize>(header.size()));
      written += header.size();
      Deflater deflater;
      std::string out;
      std::size_t from = 0;
      for (bool last = false; !last;) {
        std::size_t got = 0;
        const char* data = nullptr;
        if (entry.source.empty()) {
          got = std::min(kPiece, entry.text.size() - from);
          data = entry.text.data() + from;
          from += got;
          last = from >= entry.text.size();
        } else {
          source.read(piece.data(), static_cast<std::streamsize>(piece.size()));
          got = static_cast<std::size_t>(source.gcount());
          data = piece.data();
          last = got < piece.size();
        }
        const auto* raw = reinterpret_cast<const std::uint8_t*>(data);
        file.crc = Crc32(raw, got, file.crc);
        file.size += static_cast<std::uint32_t>(got);
        out.clear();
        deflater.Block(raw, got, last, &out);
        zip.write(out.data(), static_cast<std::streamsize>(out.size()));
        file.packed += static_cast<std::uint32_t>(out.size());
        written += out.size();
      }
      header = "PK\x03\x04" + Facts(file, time, date) + file.name;
      zip.seekp(static_cast<std::streamoff>(file.at));
      zip.write(header.data(), static_cast<std::streamsize>(header.size()));
      zip.seekp(static_cast<std::streamoff>(written));
      files.push_back(file);
    }
    std::string list;
    for (const Packed& file : files) {
      list += "PK\x01\x02";
      Put16(&list, 20);
      list += Facts(file, time, date);
      Put16(&list, 0);  // no remark
      Put16(&list, 0);
      Put16(&list, 0);
      Put32(&list, 0);
      Put32(&list, file.at);
      list += file.name;
    }
    const auto list_size = static_cast<std::uint32_t>(list.size());
    list += "PK\x05\x06";
    Put32(&list, 0);
    Put16(&list, static_cast<std::uint32_t>(files.size()));
    Put16(&list, static_cast<std::uint32_t>(files.size()));
    Put32(&list, list_size);
    Put32(&list, static_cast<std::uint32_t>(written));
    Put16(&list, 0);
    zip.write(list.data(), static_cast<std::streamsize>(list.size()));
    written += list.size();
    zip.close();
    good = !zip.fail() && !files.empty();
  }
  if (good) std::filesystem::rename(partial, path, error);
  if (!good || error) {
    std::filesystem::remove(partial, error);
    return false;
  }
  if (bytes != nullptr) *bytes = written;
  return true;
}

}  // namespace race_ai::report

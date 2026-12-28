#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

// Packs a few files into one ordinary zip, for a player to attach to a problem
// report. Only reads and writes files.
namespace race_ai::report {

struct ZipEntry {
  // The name inside the zip, plain ASCII.
  std::string name;
  // The file to take, or, when empty, the text to write.
  std::filesystem::path source;
  std::string text;
};

// Appends these bytes to a deflate stream (RFC 1951) as one block.
class Deflater {
 public:
  void Block(const std::uint8_t* data, std::size_t size, bool last,
             std::string* out);

 private:
  void Bits(std::uint32_t value, int count, std::string* out);
  std::uint64_t waiting_ = 0;
  int waiting_bits_ = 0;
  std::vector<std::int32_t> head_;
  std::vector<std::int32_t> before_;
};

[[nodiscard]] std::uint32_t Crc32(const std::uint8_t* data, std::size_t size,
                                  std::uint32_t crc = 0);

// Writes the zip whole or not at all. Files that are not there are left out.
[[nodiscard]] bool WriteZip(const std::filesystem::path& path,
                            const std::vector<ZipEntry>& entries,
                            std::uint64_t* bytes);

}  // namespace race_ai::report

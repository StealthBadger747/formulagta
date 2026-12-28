#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace race_ai::core {

struct JsonValue;
using JsonArray = std::vector<JsonValue>;
using JsonObject = std::vector<std::pair<std::string, JsonValue>>;

struct JsonValue {
  using Storage =
      std::variant<std::nullptr_t, bool, double, std::string, JsonArray, JsonObject>;

  Storage value = nullptr;

  JsonValue() = default;
  explicit JsonValue(std::nullptr_t) : value(nullptr) {}
  explicit JsonValue(bool boolean) : value(boolean) {}
  explicit JsonValue(double number) : value(number) {}
  explicit JsonValue(std::string text) : value(std::move(text)) {}
  explicit JsonValue(JsonArray array) : value(std::move(array)) {}
  explicit JsonValue(JsonObject object) : value(std::move(object)) {}

  [[nodiscard]] bool IsNull() const;
  [[nodiscard]] bool IsBool() const;
  [[nodiscard]] bool IsNumber() const;
  [[nodiscard]] bool IsString() const;
  [[nodiscard]] bool IsArray() const;
  [[nodiscard]] bool IsObject() const;

  [[nodiscard]] bool AsBool() const;
  [[nodiscard]] double AsNumber() const;
  [[nodiscard]] const std::string& AsString() const;
  [[nodiscard]] const JsonArray& AsArray() const;
  [[nodiscard]] const JsonObject& AsObject() const;

  [[nodiscard]] const JsonValue* Find(std::string_view key) const;
};

struct JsonParseResult {
  bool ok = false;
  JsonValue value;
  std::string error;
};

// Parses one complete RFC 8259 JSON value. Parsing itself allocates only
// ordinary STL storage; callers enforce file-size limits before invoking it.
JsonParseResult ParseJson(std::string_view text);

}  // namespace race_ai::core

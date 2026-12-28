#include "race_ai/core/json.hpp"

#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <vector>

namespace race_ai::core {
namespace {

constexpr int kMaximumDepth = 128;

class Parser {
 public:
  explicit Parser(std::string_view text) : text_(text) {}

  JsonParseResult Parse() {
    JsonParseResult result;
    SkipWhitespace();
    if (!ParseValue(&result.value, 0)) {
      result.error = error_;
      return result;
    }
    SkipWhitespace();
    if (position_ != text_.size()) {
      result.error = Error("unexpected trailing data");
      return result;
    }
    result.ok = true;
    return result;
  }

 private:
  bool ParseValue(JsonValue* out, int depth) {
    if (depth > kMaximumDepth) {
      return Fail("JSON nesting is too deep");
    }
    if (position_ >= text_.size()) {
      return Fail("unexpected end of JSON input");
    }
    const char current = text_[position_];
    if (current == '{') return ParseObject(out, depth);
    if (current == '[') return ParseArray(out, depth);
    if (current == '"') return ParseStringValue(out);
    if (current == 't') return ParseLiteral("true", JsonValue(true), out);
    if (current == 'f') return ParseLiteral("false", JsonValue(false), out);
    if (current == 'n') return ParseLiteral("null", JsonValue(nullptr), out);
    if (current == '-' || (current >= '0' && current <= '9')) {
      return ParseNumber(out);
    }
    return Fail("unexpected token");
  }

  bool ParseObject(JsonValue* out, int depth) {
    ++position_;
    JsonObject object;
    SkipWhitespace();
    if (Consume('}')) {
      *out = JsonValue(std::move(object));
      return true;
    }
    while (true) {
      SkipWhitespace();
      if (position_ >= text_.size() || text_[position_] != '"') {
        return Fail("expected object key string");
      }
      std::string key;
      if (!ParseString(&key)) return false;
      SkipWhitespace();
      if (!Consume(':')) return Fail("expected ':' after object key");
      SkipWhitespace();
      JsonValue value;
      if (!ParseValue(&value, depth + 1)) return false;
      bool replaced = false;
      for (auto& item : object) {
        if (item.first == key) {
          item.second = std::move(value);
          replaced = true;
          break;
        }
      }
      if (!replaced) object.emplace_back(std::move(key), std::move(value));
      SkipWhitespace();
      if (Consume('}')) {
        *out = JsonValue(std::move(object));
        return true;
      }
      if (!Consume(',')) return Fail("expected ',' or '}' in object");
    }
  }

  bool ParseArray(JsonValue* out, int depth) {
    ++position_;
    JsonArray array;
    SkipWhitespace();
    if (Consume(']')) {
      *out = JsonValue(std::move(array));
      return true;
    }
    while (true) {
      SkipWhitespace();
      JsonValue value;
      if (!ParseValue(&value, depth + 1)) return false;
      array.push_back(std::move(value));
      SkipWhitespace();
      if (Consume(']')) {
        *out = JsonValue(std::move(array));
        return true;
      }
      if (!Consume(',')) return Fail("expected ',' or ']' in array");
    }
  }

  bool ParseStringValue(JsonValue* out) {
    std::string text;
    if (!ParseString(&text)) return false;
    *out = JsonValue(std::move(text));
    return true;
  }

  bool ParseString(std::string* out) {
    if (!Consume('"')) return Fail("expected '\"'");
    out->clear();
    while (position_ < text_.size()) {
      const unsigned char character =
          static_cast<unsigned char>(text_[position_++]);
      if (character == '"') return true;
      if (character < 0x20) return Fail("unescaped control character in string");
      if (character != '\\') {
        out->push_back(static_cast<char>(character));
        continue;
      }
      if (position_ >= text_.size()) return Fail("unfinished string escape");
      const char escaped = text_[position_++];
      switch (escaped) {
        case '"': out->push_back('"'); break;
        case '\\': out->push_back('\\'); break;
        case '/': out->push_back('/'); break;
        case 'b': out->push_back('\b'); break;
        case 'f': out->push_back('\f'); break;
        case 'n': out->push_back('\n'); break;
        case 'r': out->push_back('\r'); break;
        case 't': out->push_back('\t'); break;
        case 'u': {
          unsigned int code_point = 0;
          if (!ParseHex4(&code_point)) return false;
          if (code_point >= 0xd800 && code_point <= 0xdbff) {
            if (position_ + 1 >= text_.size() || text_[position_] != '\\' ||
                text_[position_ + 1] != 'u') {
              return Fail("high surrogate without low surrogate");
            }
            position_ += 2;
            unsigned int low = 0;
            if (!ParseHex4(&low)) return false;
            if (low < 0xdc00 || low > 0xdfff) {
              return Fail("invalid low surrogate");
            }
            code_point = 0x10000 + ((code_point - 0xd800) << 10) +
                         (low - 0xdc00);
          } else if (code_point >= 0xdc00 && code_point <= 0xdfff) {
            return Fail("unexpected low surrogate");
          }
          AppendUtf8(code_point, out);
          break;
        }
        default:
          return Fail("invalid string escape");
      }
    }
    return Fail("unterminated string");
  }

  bool ParseHex4(unsigned int* out) {
    if (position_ + 4 > text_.size()) return Fail("incomplete unicode escape");
    unsigned int value = 0;
    for (int index = 0; index < 4; ++index) {
      const char digit = text_[position_++];
      value <<= 4;
      if (digit >= '0' && digit <= '9') value += static_cast<unsigned int>(digit - '0');
      else if (digit >= 'a' && digit <= 'f') value += static_cast<unsigned int>(digit - 'a' + 10);
      else if (digit >= 'A' && digit <= 'F') value += static_cast<unsigned int>(digit - 'A' + 10);
      else return Fail("invalid unicode escape digit");
    }
    *out = value;
    return true;
  }

  static void AppendUtf8(unsigned int code_point, std::string* out) {
    if (code_point <= 0x7f) {
      out->push_back(static_cast<char>(code_point));
    } else if (code_point <= 0x7ff) {
      out->push_back(static_cast<char>(0xc0 | (code_point >> 6)));
      out->push_back(static_cast<char>(0x80 | (code_point & 0x3f)));
    } else if (code_point <= 0xffff) {
      out->push_back(static_cast<char>(0xe0 | (code_point >> 12)));
      out->push_back(static_cast<char>(0x80 | ((code_point >> 6) & 0x3f)));
      out->push_back(static_cast<char>(0x80 | (code_point & 0x3f)));
    } else {
      out->push_back(static_cast<char>(0xf0 | (code_point >> 18)));
      out->push_back(static_cast<char>(0x80 | ((code_point >> 12) & 0x3f)));
      out->push_back(static_cast<char>(0x80 | ((code_point >> 6) & 0x3f)));
      out->push_back(static_cast<char>(0x80 | (code_point & 0x3f)));
    }
  }

  bool ParseNumber(JsonValue* out) {
    const std::size_t start = position_;
    if (Consume('-') && position_ >= text_.size()) {
      return Fail("invalid number");
    }
    if (Consume('0')) {
      if (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
        return Fail("leading zero in number");
      }
    } else {
      if (position_ >= text_.size() || text_[position_] < '1' || text_[position_] > '9') {
        return Fail("invalid number");
      }
      while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
        ++position_;
      }
    }
    if (Consume('.')) {
      if (position_ >= text_.size() || text_[position_] < '0' || text_[position_] > '9') {
        return Fail("invalid fraction");
      }
      while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
        ++position_;
      }
    }
    if (position_ < text_.size() && (text_[position_] == 'e' || text_[position_] == 'E')) {
      ++position_;
      if (position_ < text_.size() && (text_[position_] == '+' || text_[position_] == '-')) {
        ++position_;
      }
      if (position_ >= text_.size() || text_[position_] < '0' || text_[position_] > '9') {
        return Fail("invalid exponent");
      }
      while (position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9') {
        ++position_;
      }
    }
    const std::string token(text_.substr(start, position_ - start));
    char* end = nullptr;
    const double value = std::strtod(token.c_str(), &end);
    if (end != token.c_str() + token.size() || !std::isfinite(value)) {
      return Fail("number is not finite");
    }
    *out = JsonValue(value);
    return true;
  }

  bool ParseLiteral(std::string_view literal, JsonValue value, JsonValue* out) {
    if (text_.substr(position_, literal.size()) != literal) {
      return Fail("invalid literal");
    }
    position_ += literal.size();
    *out = std::move(value);
    return true;
  }

  void SkipWhitespace() {
    while (position_ < text_.size()) {
      const char c = text_[position_];
      if (c != ' ' && c != '\t' && c != '\r' && c != '\n') break;
      ++position_;
    }
  }

  bool Consume(char expected) {
    if (position_ < text_.size() && text_[position_] == expected) {
      ++position_;
      return true;
    }
    return false;
  }

  bool Fail(const char* message) {
    if (error_.empty()) {
      error_ = std::string(message) + " at byte " + std::to_string(position_);
    }
    return false;
  }

  std::string Error(const char* message) const {
    return std::string(message) + " at byte " + std::to_string(position_);
  }

  std::string_view text_;
  std::size_t position_ = 0;
  std::string error_;
};

}  // namespace

bool JsonValue::IsNull() const { return std::holds_alternative<std::nullptr_t>(value); }
bool JsonValue::IsBool() const { return std::holds_alternative<bool>(value); }
bool JsonValue::IsNumber() const { return std::holds_alternative<double>(value); }
bool JsonValue::IsString() const { return std::holds_alternative<std::string>(value); }
bool JsonValue::IsArray() const { return std::holds_alternative<JsonArray>(value); }
bool JsonValue::IsObject() const { return std::holds_alternative<JsonObject>(value); }

bool JsonValue::AsBool() const { return std::get<bool>(value); }
double JsonValue::AsNumber() const { return std::get<double>(value); }
const std::string& JsonValue::AsString() const { return std::get<std::string>(value); }
const JsonArray& JsonValue::AsArray() const { return std::get<JsonArray>(value); }
const JsonObject& JsonValue::AsObject() const { return std::get<JsonObject>(value); }

const JsonValue* JsonValue::Find(std::string_view key) const {
  if (!IsObject()) return nullptr;
  for (const auto& item : AsObject()) {
    if (item.first == key) return &item.second;
  }
  return nullptr;
}

JsonParseResult ParseJson(std::string_view text) { return Parser(text).Parse(); }

}  // namespace race_ai::core

#include "uav_planner/io/mini_json.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace uav_planner {

namespace {

class Parser {
 public:
  explicit Parser(std::string_view input) noexcept : input_(input) {}

  JsonValue parse_root() {
    skip_ws();
    JsonValue val = parse_value();
    skip_ws();
    if (pos_ != input_.size()) {
      throw std::runtime_error("Unexpected trailing characters in JSON input.");
    }
    return val;
  }

 private:
  void skip_ws() noexcept {
    while (pos_ < input_.size() &&
           std::isspace(static_cast<unsigned char>(input_[pos_])) != 0) {
      ++pos_;
    }
  }

  char peek() const {
    if (pos_ >= input_.size()) {
      throw std::runtime_error("Unexpected end of JSON input.");
    }
    return input_[pos_];
  }

  JsonValue parse_value() {
    skip_ws();
    const char ch = peek();
    if (ch == '{') {
      return parse_object();
    }
    if (ch == '[') {
      return parse_array();
    }
    if (ch == '"') {
      return JsonValue(parse_string());
    }
    if (ch == 't') {
      consume_literal("true");
      return JsonValue(true);
    }
    if (ch == 'f') {
      consume_literal("false");
      return JsonValue(false);
    }
    if (ch == 'n') {
      consume_literal("null");
      return JsonValue(nullptr);
    }
    if (ch == '-' || std::isdigit(static_cast<unsigned char>(ch)) != 0) {
      return JsonValue(parse_number());
    }
    throw std::runtime_error("Invalid JSON value token.");
  }

  void consume_literal(std::string_view lit) {
    if (input_.substr(pos_, lit.size()) != lit) {
      throw std::runtime_error("Invalid JSON literal.");
    }
    pos_ += lit.size();
  }

  std::string parse_string() {
    if (peek() != '"') {
      throw std::runtime_error("Expected '\"' at start of JSON string.");
    }
    ++pos_;
    std::string out;
    while (pos_ < input_.size()) {
      const char ch = input_[pos_++];
      if (ch == '"') {
        return out;
      }
      if (ch == '\\') {
        if (pos_ >= input_.size()) {
          throw std::runtime_error("Unterminated escape sequence in JSON string.");
        }
        const char esc = input_[pos_++];
        switch (esc) {
          case '"':
            out.push_back('"');
            break;
          case '\\':
            out.push_back('\\');
            break;
          case '/':
            out.push_back('/');
            break;
          case 'b':
            out.push_back('\b');
            break;
          case 'f':
            out.push_back('\f');
            break;
          case 'n':
            out.push_back('\n');
            break;
          case 'r':
            out.push_back('\r');
            break;
          case 't':
            out.push_back('\t');
            break;
          default:
            out.push_back(esc);
            break;
        }
      } else {
        out.push_back(ch);
      }
    }
    throw std::runtime_error("Unterminated JSON string.");
  }

  double parse_number() {
    const std::size_t start = pos_;
    if (input_[pos_] == '-') {
      ++pos_;
    }
    while (pos_ < input_.size() && std::isdigit(static_cast<unsigned char>(input_[pos_])) != 0) {
      ++pos_;
    }
    if (pos_ < input_.size() && input_[pos_] == '.') {
      ++pos_;
      while (pos_ < input_.size() && std::isdigit(static_cast<unsigned char>(input_[pos_])) != 0) {
        ++pos_;
      }
    }
    if (pos_ < input_.size() && (input_[pos_] == 'e' || input_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < input_.size() && (input_[pos_] == '+' || input_[pos_] == '-')) {
        ++pos_;
      }
      while (pos_ < input_.size() && std::isdigit(static_cast<unsigned char>(input_[pos_])) != 0) {
        ++pos_;
      }
    }
    const std::string token(input_.substr(start, pos_ - start));
    char* end_ptr = nullptr;
    const double val = std::strtod(token.c_str(), &end_ptr);
    if (end_ptr != token.c_str() + token.size() || !std::isfinite(val)) {
      throw std::runtime_error("Invalid JSON number: " + token);
    }
    return val;
  }

  JsonValue parse_array() {
    ++pos_;  // consume '['
    JsonValue::Array arr;
    skip_ws();
    if (peek() == ']') {
      ++pos_;
      return JsonValue(std::move(arr));
    }
    while (true) {
      arr.push_back(parse_value());
      skip_ws();
      const char next = peek();
      if (next == ']') {
        ++pos_;
        return JsonValue(std::move(arr));
      }
      if (next != ',') {
        throw std::runtime_error("Expected ',' or ']' in JSON array.");
      }
      ++pos_;
    }
  }

  JsonValue parse_object() {
    ++pos_;  // consume '{'
    JsonValue::Object obj;
    skip_ws();
    if (peek() == '}') {
      ++pos_;
      return JsonValue(std::move(obj));
    }
    while (true) {
      skip_ws();
      std::string key = parse_string();
      skip_ws();
      if (peek() != ':') {
        throw std::runtime_error("Expected ':' after JSON object key.");
      }
      ++pos_;
      JsonValue val = parse_value();
      obj.emplace(std::move(key), std::move(val));
      skip_ws();
      const char next = peek();
      if (next == '}') {
        ++pos_;
        return JsonValue(std::move(obj));
      }
      if (next != ',') {
        throw std::runtime_error("Expected ',' or '}' in JSON object.");
      }
      ++pos_;
    }
  }

  std::string_view input_;
  std::size_t pos_{0};
};

}  // namespace

JsonValue JsonValue::parse(std::string_view input) {
  Parser parser(input);
  return parser.parse_root();
}

std::string json_escape_string(std::string_view text) {
  std::string out;
  out.reserve(text.size() + 4);
  for (const char ch : text) {
    switch (ch) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        out.push_back(ch);
        break;
    }
  }
  return out;
}

}  // namespace uav_planner

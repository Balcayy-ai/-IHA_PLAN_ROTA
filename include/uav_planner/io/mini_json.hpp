#pragma once

#include <cstddef>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace uav_planner {

/// Lightweight zero-dependency RFC-8259 JSON DOM value for the C++20 Engine RPC bridge.
class JsonValue {
 public:
  using Array = std::vector<JsonValue>;
  using Object = std::map<std::string, JsonValue, std::less<>>;
  using Storage = std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;

  JsonValue() noexcept : data_(nullptr) {}
  JsonValue(std::nullptr_t) noexcept : data_(nullptr) {}
  JsonValue(bool value) noexcept : data_(value) {}
  JsonValue(double value) noexcept : data_(value) {}
  JsonValue(int value) noexcept : data_(static_cast<double>(value)) {}
  JsonValue(std::string value) noexcept : data_(std::move(value)) {}
  JsonValue(Array value) noexcept : data_(std::move(value)) {}
  JsonValue(Object value) noexcept : data_(std::move(value)) {}

  [[nodiscard]] bool is_null() const noexcept { return std::holds_alternative<std::nullptr_t>(data_); }
  [[nodiscard]] bool is_bool() const noexcept { return std::holds_alternative<bool>(data_); }
  [[nodiscard]] bool is_number() const noexcept { return std::holds_alternative<double>(data_); }
  [[nodiscard]] bool is_string() const noexcept { return std::holds_alternative<std::string>(data_); }
  [[nodiscard]] bool is_array() const noexcept { return std::holds_alternative<Array>(data_); }
  [[nodiscard]] bool is_object() const noexcept { return std::holds_alternative<Object>(data_); }

  [[nodiscard]] bool as_bool(bool fallback = false) const noexcept {
    return is_bool() ? std::get<bool>(data_) : fallback;
  }
  [[nodiscard]] double as_double(double fallback = 0.0) const noexcept {
    return is_number() ? std::get<double>(data_) : fallback;
  }
  [[nodiscard]] int as_int(int fallback = 0) const noexcept {
    return is_number() ? static_cast<int>(std::get<double>(data_)) : fallback;
  }
  [[nodiscard]] const std::string& as_string() const {
    if (!is_string()) {
      throw std::runtime_error("JsonValue is not a string.");
    }
    return std::get<std::string>(data_);
  }
  [[nodiscard]] std::string as_string_or(std::string fallback) const {
    return is_string() ? std::get<std::string>(data_) : std::move(fallback);
  }
  [[nodiscard]] const Array& as_array() const {
    if (!is_array()) {
      throw std::runtime_error("JsonValue is not an array.");
    }
    return std::get<Array>(data_);
  }
  [[nodiscard]] const Object& as_object() const {
    if (!is_object()) {
      throw std::runtime_error("JsonValue is not an object.");
    }
    return std::get<Object>(data_);
  }

  [[nodiscard]] bool contains(std::string_view key) const noexcept {
    if (!is_object()) {
      return false;
    }
    return std::get<Object>(data_).find(key) != std::get<Object>(data_).end();
  }

  [[nodiscard]] const JsonValue& at(std::string_view key) const {
    const auto& obj = as_object();
    const auto it = obj.find(key);
    if (it == obj.end()) {
      throw std::runtime_error("Missing JSON key: " + std::string(key));
    }
    return it->second;
  }

  [[nodiscard]] const JsonValue* find(std::string_view key) const noexcept {
    if (!is_object()) {
      return nullptr;
    }
    const auto& obj = std::get<Object>(data_);
    const auto it = obj.find(key);
    return (it == obj.end()) ? nullptr : &it->second;
  }

  [[nodiscard]] static JsonValue parse(std::string_view input);

 private:
  Storage data_;
};

[[nodiscard]] std::string json_escape_string(std::string_view text);

}  // namespace uav_planner

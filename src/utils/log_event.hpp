// Copyright 2025 Polymath Robotics, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <exception>
#include <filesystem>
#include <optional>
#include <ostream>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

#if __has_include(<magic_enum/magic_enum.hpp>)
  #include <magic_enum/magic_enum.hpp>
#elif __has_include(<magic_enum.hpp>)
  #include <magic_enum.hpp>
#else
  #error "magic_enum header not found"
#endif

#include "rclcpp/logging.hpp"

namespace livekit_ros2_bridge
{

constexpr std::string_view kUnknownFieldValue = "<unknown>";
constexpr std::string_view kUnknownExceptionValue = "unknown_exception";

// Builds event=<name> plus ordered key=value fields; keys must be log-parser-safe. Plain string values are
// bare when safe, quoted when they hold a space, quote, backslash, equals sign or control character.
// Free text (errors, hints) uses fieldQuoted/fieldOrQuoted, which always quote so `error="` stays searchable.
class LogEvent
{
public:
  explicit LogEvent(rclcpp::Logger logger, std::string_view name)
  : logger_(std::move(logger))
  {
    message_ << std::boolalpha << "event=" << name;
  }

  LogEvent(const LogEvent &) = delete;
  LogEvent & operator=(const LogEvent &) = delete;
  LogEvent(LogEvent &&) = default;
  LogEvent & operator=(LogEvent &&) = default;

  // Anything convertible to std::string_view (std::string, char *, char arrays, ...) and filesystem
  // paths take the plain-string path, bare when safe and quoted otherwise; other types are streamed.
  template <typename T>
  LogEvent & field(std::string_view key, const T & value) &
  {
    message_ << " " << key << "=";
    appendValue(value);
    return *this;
  }

  template <typename T>
  LogEvent && field(std::string_view key, const T & value) &&
  {
    static_cast<LogEvent &>(*this).field(key, value);
    return std::move(*this);
  }

  // Always quotes and escapes a string value so key=value log parsing stays intact regardless
  // of the string's contents. Use for free text such as error messages, even when the text
  // would be safe bare.
  LogEvent & fieldQuoted(std::string_view key, std::string_view value) &
  {
    message_ << " " << key << "=";
    appendQuoted(value);
    return *this;
  }

  LogEvent && fieldQuoted(std::string_view key, std::string_view value) &&
  {
    static_cast<LogEvent &>(*this).fieldQuoted(key, value);
    return std::move(*this);
  }

  // A null pointer cannot become a std::string_view, so it renders the unquoted `<null>`
  // like field(const char *). This overload also keeps string literals unambiguous.
  LogEvent & fieldQuoted(std::string_view key, const char * value) &
  {
    if (value == nullptr) {
      message_ << " " << key << "=<null>";
      return *this;
    }
    return fieldQuoted(key, std::string_view(value));
  }

  LogEvent && fieldQuoted(std::string_view key, const char * value) &&
  {
    static_cast<LogEvent &>(*this).fieldQuoted(key, value);
    return std::move(*this);
  }

  template <typename T>
  LogEvent & fieldEnum(std::string_view key, T value) &
  {
    message_ << " " << key << "=" << magic_enum::enum_name(value);
    return *this;
  }

  template <typename T>
  LogEvent && fieldEnum(std::string_view key, T value) &&
  {
    static_cast<LogEvent &>(*this).fieldEnum(key, value);
    return std::move(*this);
  }

  // Follows field(), so string values are bare when safe and quoted otherwise.
  template <typename T>
  LogEvent & fieldIf(bool include, std::string_view key, const T & value) &
  {
    if (include) {
      field(key, value);
    }
    return *this;
  }

  template <typename T>
  LogEvent && fieldIf(bool include, std::string_view key, const T & value) &&
  {
    static_cast<LogEvent &>(*this).fieldIf(include, key, value);
    return std::move(*this);
  }

  // Skips empty values; others follow field(), so they are bare when safe and quoted otherwise.
  LogEvent & fieldIfNotEmpty(std::string_view key, const std::string & value) &
  {
    if (!value.empty()) {
      field(key, value);
    }
    return *this;
  }

  LogEvent && fieldIfNotEmpty(std::string_view key, const std::string & value) &&
  {
    static_cast<LogEvent &>(*this).fieldIfNotEmpty(key, value);
    return std::move(*this);
  }

  LogEvent & fieldIfNotEmpty(std::string_view key, std::string_view value) &
  {
    if (!value.empty()) {
      field(key, value);
    }
    return *this;
  }

  LogEvent && fieldIfNotEmpty(std::string_view key, std::string_view value) &&
  {
    static_cast<LogEvent &>(*this).fieldIfNotEmpty(key, value);
    return std::move(*this);
  }

  LogEvent & fieldIfNotEmpty(std::string_view key, const char * value) &
  {
    if (value != nullptr && value[0] != '\0') {
      field(key, value);
    }
    return *this;
  }

  LogEvent && fieldIfNotEmpty(std::string_view key, const char * value) &&
  {
    static_cast<LogEvent &>(*this).fieldIfNotEmpty(key, value);
    return std::move(*this);
  }

  // Plain string counterparts of field: an empty value renders the bare fallback, anything else
  // is bare when safe and quoted otherwise. The fallback is never quoted.
  LogEvent & fieldOr(std::string_view key, std::string_view value, std::string_view fallback = kUnknownFieldValue) &
  {
    message_ << " " << key << "=";
    if (value.empty()) {
      message_ << fallback;
      return *this;
    }
    appendPlainString(value);
    return *this;
  }

  LogEvent && fieldOr(std::string_view key, std::string_view value, std::string_view fallback = kUnknownFieldValue) &&
  {
    static_cast<LogEvent &>(*this).fieldOr(key, value, fallback);
    return std::move(*this);
  }

  LogEvent & fieldOr(std::string_view key, const char * value, std::string_view fallback = kUnknownFieldValue) &
  {
    message_ << " " << key << "=";
    if (value == nullptr || value[0] == '\0') {
      message_ << fallback;
      return *this;
    }
    appendPlainString(value);
    return *this;
  }

  LogEvent && fieldOr(std::string_view key, const char * value, std::string_view fallback = kUnknownFieldValue) &&
  {
    static_cast<LogEvent &>(*this).fieldOr(key, value, fallback);
    return std::move(*this);
  }

  // String-like contents (std::string, std::string_view, char pointers) follow the plain-string
  // overloads above, so an empty or null string renders the fallback like a missing value.
  template <typename T>
  LogEvent & fieldOr(
    std::string_view key, const std::optional<T> & value, std::string_view fallback = kUnknownFieldValue) &
  {
    if (!value.has_value()) {
      message_ << " " << key << "=" << fallback;
      return *this;
    }
    if constexpr (kIsStringLike<T>) {
      return fieldOr(key, *value, fallback);
    } else {
      message_ << " " << key << "=";
      appendValue(*value);
      return *this;
    }
  }

  template <typename T>
  LogEvent && fieldOr(
    std::string_view key, const std::optional<T> & value, std::string_view fallback = kUnknownFieldValue) &&
  {
    static_cast<LogEvent &>(*this).fieldOr(key, value, fallback);
    return std::move(*this);
  }

  // Quoted counterpart of fieldOr for free-text strings such as library error messages: an
  // empty value renders the unquoted fallback, anything else is quoted and escaped.
  LogEvent & fieldOrQuoted(
    std::string_view key, std::string_view value, std::string_view fallback = kUnknownFieldValue) &
  {
    if (value.empty()) {
      message_ << " " << key << "=" << fallback;
      return *this;
    }
    return fieldQuoted(key, value);
  }

  LogEvent && fieldOrQuoted(
    std::string_view key, std::string_view value, std::string_view fallback = kUnknownFieldValue) &&
  {
    static_cast<LogEvent &>(*this).fieldOrQuoted(key, value, fallback);
    return std::move(*this);
  }

  // A null pointer cannot become a std::string_view, so it renders the unquoted fallback.
  LogEvent & fieldOrQuoted(std::string_view key, const char * value, std::string_view fallback = kUnknownFieldValue) &
  {
    if (value == nullptr) {
      message_ << " " << key << "=" << fallback;
      return *this;
    }
    return fieldOrQuoted(key, std::string_view(value), fallback);
  }

  LogEvent && fieldOrQuoted(std::string_view key, const char * value, std::string_view fallback = kUnknownFieldValue) &&
  {
    static_cast<LogEvent &>(*this).fieldOrQuoted(key, value, fallback);
    return std::move(*this);
  }

  // Quoting variants of fieldOr: a present optional always renders its value (even empty,
  // as `""`), so the log can never diverge from what the client was told.
  template <typename T>
  LogEvent & fieldOrQuoted(
    std::string_view key, const std::optional<T> & value, std::string_view fallback = kUnknownFieldValue) &
  {
    if (value.has_value()) {
      return fieldQuoted(key, *value);
    }
    message_ << " " << key << "=" << fallback;
    return *this;
  }

  template <typename T>
  LogEvent && fieldOrQuoted(
    std::string_view key, const std::optional<T> & value, std::string_view fallback = kUnknownFieldValue) &&
  {
    static_cast<LogEvent &>(*this).fieldOrQuoted(key, value, fallback);
    return std::move(*this);
  }

  template <typename T>
  LogEvent & fieldEnumOr(
    std::string_view key, const std::optional<T> & value, std::string_view fallback = kUnknownFieldValue) &
  {
    if (value.has_value()) {
      return fieldEnum(key, value.value());
    }
    message_ << " " << key << "=" << fallback;
    return *this;
  }

  template <typename T>
  LogEvent && fieldEnumOr(
    std::string_view key, const std::optional<T> & value, std::string_view fallback = kUnknownFieldValue) &&
  {
    static_cast<LogEvent &>(*this).fieldEnumOr(key, value, fallback);
    return std::move(*this);
  }

  LogEvent & fieldException(std::string_view key, std::exception_ptr error) &
  {
    if (error == nullptr) {
      message_ << " " << key << "=" << kUnknownExceptionValue;
      return *this;
    }

    try {
      std::rethrow_exception(error);
    } catch (const std::exception & exc) {
      // Exception text is free text and can contain client input, so it is quoted.
      fieldQuoted(key, exc.what());
    } catch (...) {
      message_ << " " << key << "=" << kUnknownExceptionValue;
    }
    return *this;
  }

  LogEvent && fieldException(std::string_view key, std::exception_ptr error) &&
  {
    static_cast<LogEvent &>(*this).fieldException(key, std::move(error));
    return std::move(*this);
  }

  std::string str() const
  {
    return message_.str();
  }

  void debug() const
  {
    RCLCPP_DEBUG_STREAM(logger_, str());
  }

  void info() const
  {
    RCLCPP_INFO_STREAM(logger_, str());
  }

  void warn() const
  {
    RCLCPP_WARN_STREAM(logger_, str());
  }

  void error() const
  {
    RCLCPP_ERROR_STREAM(logger_, str());
  }

private:
  template <typename T>
  static constexpr bool kIsStringLike = std::is_convertible_v<const T &, std::string_view>;

  // Null char pointers and nullptr render as <null>; nullptr is not a pointer type but converts to const char *.
  template <typename T>
  void appendValue(const T & value)
  {
    if constexpr (std::is_null_pointer_v<T>) {
      message_ << "<null>";
    } else if constexpr (kIsStringLike<T>) {
      if constexpr (std::is_pointer_v<T>) {
        if (value == nullptr) {
          message_ << "<null>";
          return;
        }
      }
      appendPlainString(std::string_view(value));
    } else if constexpr (std::is_same_v<T, std::filesystem::path>) {
      appendPlainString(value.string());
    } else {
      message_ << value;
    }
  }

  // Unsafe bare: a space, control character (including NUL), DEL, double quote, backslash or equals
  // sign, which could split or forge key=value pairs. Other ASCII, UTF-8 and empty values are safe.
  static bool isSafeBare(std::string_view value)
  {
    for (const char character : value) {
      const auto byte = static_cast<unsigned char>(character);
      if (byte <= 0x20U || byte == 0x7FU || character == '"' || character == '\\' || character == '=') {
        return false;
      }
    }
    return true;
  }

  void appendPlainString(std::string_view value)
  {
    if (isSafeBare(value)) {
      message_ << value;
      return;
    }
    appendQuoted(value);
  }

  void appendQuoted(std::string_view value)
  {
    message_ << "\"";
    for (const char character : value) {
      switch (character) {
        case '\\':
          message_ << "\\\\";
          break;
        case '"':
          message_ << "\\\"";
          break;
        case '\n':
          message_ << "\\n";
          break;
        case '\r':
          message_ << "\\r";
          break;
        case '\t':
          message_ << "\\t";
          break;
        default:
          appendQuotedCharacter(character);
          break;
      }
    }
    message_ << "\"";
  }

  // Control characters (below 0x20, plus DEL) would corrupt single-line log parsing, so they
  // are written as a fixed two-digit \xNN escape. Bytes of 0x80 and above, i.e. non-ASCII UTF-8,
  // pass through unchanged so international text stays readable.
  void appendQuotedCharacter(char character)
  {
    constexpr char kHexDigits[] = "0123456789abcdef";
    const auto byte = static_cast<unsigned char>(character);
    if (byte >= 0x20U && byte != 0x7FU) {
      message_ << character;
      return;
    }
    message_ << "\\x" << kHexDigits[byte >> 4U] << kHexDigits[byte & 0x0FU];
  }

  rclcpp::Logger logger_;
  std::ostringstream message_;
};

}  // namespace livekit_ros2_bridge

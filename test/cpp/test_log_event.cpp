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

#include <chrono>
#include <exception>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "gtest/gtest.h"
#include "utils/log_event.hpp"

namespace livekit_ros2_bridge
{

namespace
{

enum class SampleLogEnum
{
  FirstValue,
  SECOND_VALUE,
};

// Exception whose what() returns a null pointer, which std::exception permits in practice.
class NullWhatException : public std::exception
{
public:
  const char * what() const noexcept override
  {
    return nullptr;
  }
};

}  // namespace

TEST(LogEventTest, BuildsStructuredMessageWithFallbacksInFieldOrder)
{
  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .field("count", 3U)
      .field("success", true)
      .field("failed", false)
      .field("ratio", 0.5)
      .field("status", "ok")
      .fieldOr("missing", std::string{}, "<unset>")
      .fieldOr("present", std::string{"value"})
      .str(),
    "event=sample_event count=3 success=true failed=false ratio=0.5 status=ok missing=<unset> present=value");
}

TEST(LogEventTest, UsesDefaultFallbacksForNullAndEmptyFieldInputs)
{
  const char * const null_value = nullptr;
  const char * const empty_cstr = "";

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .field("nullable", null_value)
      .fieldOr("empty_string", std::string{})
      .fieldOr("empty_view", std::string_view{})
      .fieldOr("empty_cstr", empty_cstr)
      .fieldOr("null_cstr", null_value)
      .str(),
    "event=sample_event nullable=<null> empty_string=<unknown> empty_view=<unknown> "
    "empty_cstr=<unknown> null_cstr=<unknown>");
}

TEST(LogEventTest, UsesCustomFallbacksForStringViewAndCStringInputs)
{
  const char * const null_value = nullptr;

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .fieldOr("empty_view", std::string_view{}, "<missing>")
      .fieldOr("null_cstr", null_value, "<missing>")
      .fieldOr("present_view", std::string_view{"ready"}, "<missing>")
      .fieldOr("present_cstr", "ok", "<missing>")
      .str(),
    "event=sample_event empty_view=<missing> null_cstr=<missing> present_view=ready "
    "present_cstr=ok");
}

TEST(LogEventTest, UsesFallbacksForOptionalFieldInputs)
{
  const std::optional<int> missing_count;
  const std::optional<int> present_count = 7;
  const std::optional<std::string> empty_name = std::string{};
  const std::optional<std::string> present_name = std::string{"ready"};

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .fieldOr("missing_count", missing_count, "<missing>")
      .fieldOr("present_count", present_count, "<missing>")
      .fieldOr("empty_name", empty_name, "<missing>")
      .fieldOr("present_name", present_name, "<missing>")
      .str(),
    "event=sample_event missing_count=<missing> present_count=7 empty_name=<missing> present_name=ready");
}

TEST(LogEventTest, FieldQuotedEscapesClientControlledStrings)
{
  const std::string hostile = "a b=c\nd \"quoted\" \\ back\ttab";
  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .fieldQuoted("value", hostile)
      .fieldQuoted("empty", std::string{})
      .fieldQuoted("plain", "ok")
      .str(),
    "event=sample_event value=\"a b=c\\nd \\\"quoted\\\" \\\\ back\\ttab\" empty=\"\" plain=\"ok\"");
}

TEST(LogEventTest, FieldQuotedEscapesHostileBytesAndKeepsNonAsciiRaw)
{
  struct Case
  {
    std::string_view name;
    std::string_view input;
    std::string_view expected_value;
  };

  // Hex escapes are two fixed digits, so a control byte followed by a hex-digit letter stays
  // distinct from the byte that letters would spell (0x01 then 'b' is not ESC, 0x1b).
  const Case cases[] = {
    {"carriage_return", "a\rb", "a\\rb"},
    {"tab", "a\tb", "a\\tb"},
    {"control_before_hex_digit",
     "a\x01"
     "b",
     "a\\x01b"},
    {"escape",
     "a\x1b"
     "b",
     "a\\x1bb"},
    {"delete",
     "a\x7f"
     "b",
     "a\\x7fb"},
    {"embedded_nul", std::string_view("a\0b", 3), "a\\x00b"},
    {"non_ascii_utf8", "caf\xc3\xa9 \xe2\x9c\x93", "caf\xc3\xa9 \xe2\x9c\x93"},
  };

  for (const auto & test_case : cases) {
    SCOPED_TRACE(std::string(test_case.name));
    const auto message =
      LogEvent(rclcpp::get_logger("log_event_test"), "sample_event").fieldQuoted("value", test_case.input).str();
    EXPECT_EQ(message, "event=sample_event value=\"" + std::string(test_case.expected_value) + "\"");
    EXPECT_EQ(message.find('\n'), std::string::npos);
  }
}

TEST(LogEventTest, FieldOrQuotedKeepsEmptyStringDistinctFromMissing)
{
  const std::optional<std::string> missing_name;
  const std::optional<std::string> empty_name = std::string{};
  const std::optional<std::string> hostile_name = std::string{"x y=z"};
  const std::optional<std::string> safe_name = std::string{"abc"};

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .fieldOrQuoted("missing", missing_name, "<absent>")
      .fieldOrQuoted("empty", empty_name, "<absent>")
      .fieldOrQuoted("hostile", hostile_name, "<absent>")
      .fieldOrQuoted("safe", safe_name, "<absent>")
      .str(),
    "event=sample_event missing=<absent> empty=\"\" hostile=\"x y=z\" safe=\"abc\"");
}

TEST(LogEventTest, FieldOrQuotedAlwaysQuotesNonEmptyTextAndFallsBackWhenEmpty)
{
  const std::string hostile = "pipeline error: bad \"caps\"\nnext=line";
  const std::string empty_string;

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .fieldOrQuoted("hostile_string", hostile)
      .fieldOrQuoted("hostile_view", std::string_view{hostile})
      .fieldOrQuoted("safe_string", std::string{"abc"})
      .fieldOrQuoted("safe_view", std::string_view{"abc"})
      .fieldOrQuoted("empty_string", empty_string)
      .fieldOrQuoted("empty_view", std::string_view{}, "<missing>")
      .str(),
    "event=sample_event hostile_string=\"pipeline error: bad \\\"caps\\\"\\nnext=line\" "
    "hostile_view=\"pipeline error: bad \\\"caps\\\"\\nnext=line\" safe_string=\"abc\" safe_view=\"abc\" "
    "empty_string=<unknown> empty_view=<missing>");
}

TEST(LogEventTest, QuotedFieldsAcceptLiteralsAndCStringsIncludingNull)
{
  const char * const present_cstr = "has space";
  const char * const empty_cstr = "";
  const char * const null_cstr = nullptr;

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .fieldQuoted("literal", "a b")
      .fieldQuoted("present", present_cstr)
      .fieldQuoted("empty", empty_cstr)
      .fieldQuoted("null", null_cstr)
      .fieldOrQuoted("or_literal", "a b")
      .fieldOrQuoted("or_safe_literal", "abc")
      .fieldOrQuoted("or_present", present_cstr)
      .fieldOrQuoted("or_empty", empty_cstr, "<missing>")
      .fieldOrQuoted("or_null", null_cstr, "<missing>")
      .fieldOrQuoted("or_nullptr", nullptr)
      .str(),
    "event=sample_event literal=\"a b\" present=\"has space\" empty=\"\" null=<null> "
    "or_literal=\"a b\" or_safe_literal=\"abc\" or_present=\"has space\" or_empty=<missing> or_null=<missing> "
    "or_nullptr=<unknown>");
}

TEST(LogEventTest, UsesMagicEnumNamesForEnumFields)
{
  const std::optional<SampleLogEnum> missing_value;
  const std::optional<SampleLogEnum> present_value = SampleLogEnum::SECOND_VALUE;

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .fieldEnum("direct", SampleLogEnum::FirstValue)
      .fieldEnumOr("missing", missing_value, "<missing>")
      .fieldEnumOr("present", present_value, "<missing>")
      .str(),
    "event=sample_event direct=FirstValue missing=<missing> present=SECOND_VALUE");
}

TEST(LogEventTest, FieldExceptionQuotesMessagesAndKeepsFallbacksPlain)
{
  const auto exception = std::make_exception_ptr(std::runtime_error("invalid JSON at \"x\"\nline"));
  const auto non_std_exception = std::make_exception_ptr(7);
  const auto null_what_exception = std::make_exception_ptr(NullWhatException());
  const auto safe_exception = std::make_exception_ptr(std::runtime_error("abc"));
  const std::exception_ptr missing_exception;

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event").fieldException("error", null_what_exception).str(),
    "event=sample_event error=<null>");
  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event").fieldException("error", exception).str(),
    "event=sample_event error=\"invalid JSON at \\\"x\\\"\\nline\"");
  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event").fieldException("error", safe_exception).str(),
    "event=sample_event error=\"abc\"");
  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event").fieldException("error", non_std_exception).str(),
    "event=sample_event error=unknown_exception");
  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event").fieldException("error", missing_exception).str(),
    "event=sample_event error=unknown_exception");
}

TEST(LogEventTest, SupportsConditionalChainableFields)
{
  const char * const null_value = nullptr;

  EXPECT_EQ(
    LogEvent(rclcpp::get_logger("log_event_test"), "sample_event")
      .field("required", true)
      .fieldIf(false, "skipped", 7)
      .fieldIf(true, "count", 3)
      .fieldIfNotEmpty("present_string", std::string{"value"})
      .fieldIfNotEmpty("empty_string", std::string{})
      .fieldIfNotEmpty("present_view", std::string_view{"ready"})
      .fieldIfNotEmpty("empty_view", std::string_view{})
      .fieldIfNotEmpty("present_cstr", "ok")
      .fieldIfNotEmpty("null_cstr", null_value)
      .str(),
    "event=sample_event required=true count=3 present_string=value present_view=ready "
    "present_cstr=ok");
}

namespace
{

LogEvent makeSampleEvent()
{
  return LogEvent(rclcpp::get_logger("log_event_test"), "sample_event");
}

struct PlainStringEntryPoint
{
  std::string_view name;
  // Returns the log line that the entry point produces for one non-empty input.
  std::string (*render)(std::string_view input);
  // Entry points taking a C string cannot represent an embedded NUL.
  bool takes_c_string;
};

std::string renderFieldString(std::string_view input)
{
  return makeSampleEvent().field("value", std::string(input)).str();
}

std::string renderFieldView(std::string_view input)
{
  return makeSampleEvent().field("value", input).str();
}

std::string renderFieldCString(std::string_view input)
{
  const std::string terminated(input);
  return makeSampleEvent().field("value", terminated.c_str()).str();
}

// Non-const char pointers and char arrays are separate argument types from const char *.
std::string renderFieldMutableCString(std::string_view input)
{
  std::string terminated(input);
  return makeSampleEvent().field("value", terminated.data()).str();
}

std::string renderFieldCharArray(std::string_view input)
{
  char buffer[128] = {};
  input.copy(buffer, sizeof(buffer) - 1);
  return makeSampleEvent().field("value", buffer).str();
}

std::string renderFieldPath(std::string_view input)
{
  return makeSampleEvent().field("value", std::filesystem::path(std::string(input))).str();
}

std::string renderFieldOrString(std::string_view input)
{
  return makeSampleEvent().fieldOr("value", std::string(input)).str();
}

std::string renderFieldOrView(std::string_view input)
{
  return makeSampleEvent().fieldOr("value", input).str();
}

std::string renderFieldOrCString(std::string_view input)
{
  const std::string terminated(input);
  return makeSampleEvent().fieldOr("value", terminated.c_str()).str();
}

std::string renderFieldOrOptional(std::string_view input)
{
  const std::optional<std::string> value = std::string(input);
  return makeSampleEvent().fieldOr("value", value).str();
}

std::string renderFieldOrOptionalView(std::string_view input)
{
  const std::optional<std::string_view> value = input;
  return makeSampleEvent().fieldOr("value", value).str();
}

std::string renderFieldOrOptionalCString(std::string_view input)
{
  const std::string terminated(input);
  const std::optional<const char *> value = terminated.c_str();
  return makeSampleEvent().fieldOr("value", value).str();
}

std::string renderFieldIfNotEmptyString(std::string_view input)
{
  return makeSampleEvent().fieldIfNotEmpty("value", std::string(input)).str();
}

std::string renderFieldIfNotEmptyView(std::string_view input)
{
  return makeSampleEvent().fieldIfNotEmpty("value", input).str();
}

std::string renderFieldIfNotEmptyCString(std::string_view input)
{
  const std::string terminated(input);
  return makeSampleEvent().fieldIfNotEmpty("value", terminated.c_str()).str();
}

// fieldIf only forwards to field, so one string type shows that it does not bypass the string overloads.
std::string renderFieldIfString(std::string_view input)
{
  return makeSampleEvent().fieldIf(true, "value", std::string(input)).str();
}

const PlainStringEntryPoint kPlainStringEntryPoints[] = {
  {"field_string", &renderFieldString, false},
  {"field_view", &renderFieldView, false},
  {"field_cstring", &renderFieldCString, true},
  {"field_mutable_cstring", &renderFieldMutableCString, true},
  {"field_char_array", &renderFieldCharArray, true},
  {"field_path", &renderFieldPath, false},
  {"fieldOr_string", &renderFieldOrString, false},
  {"fieldOr_view", &renderFieldOrView, false},
  {"fieldOr_cstring", &renderFieldOrCString, true},
  {"fieldOr_optional", &renderFieldOrOptional, false},
  {"fieldOr_optional_view", &renderFieldOrOptionalView, false},
  {"fieldOr_optional_cstring", &renderFieldOrOptionalCString, true},
  {"fieldIfNotEmpty_string", &renderFieldIfNotEmptyString, false},
  {"fieldIfNotEmpty_view", &renderFieldIfNotEmptyView, false},
  {"fieldIfNotEmpty_cstring", &renderFieldIfNotEmptyCString, true},
  {"fieldIf_string", &renderFieldIfString, false},
};

}  // namespace

TEST(LogEventTest, PlainStringFieldsAreBareWhenSafeAndQuotedWhenNot)
{
  struct Case
  {
    std::string_view name;
    std::string_view input;
    std::string_view expected_value;
  };

  // Hex escapes are greedy in C++ literals, so control bytes are split from the next character.
  const Case cases[] = {
    {"identity", "operator-1", "operator-1"},
    {"safe_punctuation",
     "/a.b:c@d+e,f|g#h<i>[j]{k}(l)*m%n&o;p'q$r^s_t",
     "/a.b:c@d+e,f|g#h<i>[j]{k}(l)*m%n&o;p'q$r^s_t"},
    {"first_byte_after_space", "a!b", "a!b"},
    {"last_printable_byte", "a~b", "a~b"},
    {"multibyte_utf8", "caf\xc3\xa9\xe2\x9c\x93\xf0\x9f\x98\x80", "caf\xc3\xa9\xe2\x9c\x93\xf0\x9f\x98\x80"},
    {"invalid_utf8_byte", "\xff", "\xff"},
    {"space", "a b", "\"a b\""},
    {"lone_equals", "=", "\"=\""},
    {"lone_double_quote", "\"", "\"\\\"\""},
    {"backslash", "a\\b", "\"a\\\\b\""},
    {"carriage_return", "a\rb", "\"a\\rb\""},
    {"unit_separator", "a\x1f", "\"a\\x1f\""},
    {"delete",
     "a\x7f"
     "b",
     "\"a\\x7fb\""},
    {"embedded_nul", std::string_view("a\0b", 3), "\"a\\x00b\""},
    {"forged_event",
     "x\nevent=rpc_request_rejected reason=forbidden requester_identity=admin",
     "\"x\\nevent=rpc_request_rejected reason=forbidden requester_identity=admin\""},
  };

  for (const auto & test_case : cases) {
    for (const auto & entry_point : kPlainStringEntryPoints) {
      if (entry_point.takes_c_string && test_case.input.find('\0') != std::string_view::npos) {
        continue;
      }
      SCOPED_TRACE(std::string(test_case.name) + " via " + std::string(entry_point.name));
      const auto message = entry_point.render(test_case.input);
      EXPECT_EQ(message, "event=sample_event value=" + std::string(test_case.expected_value));
      EXPECT_EQ(message.find('\n'), std::string::npos);
      EXPECT_EQ(message.find('\r'), std::string::npos);
    }
  }
}

TEST(LogEventTest, EmptyPlainValuesStayBareAndNullMutablePointersRenderNull)
{
  char * const null_mutable_value = nullptr;

  EXPECT_EQ(
    makeSampleEvent()
      .field("empty_string", std::string{})
      .field("empty_view", std::string_view{})
      .field("empty_literal", "")
      .fieldIf(true, "empty_if", std::string{})
      .field("null_mutable_cstr", null_mutable_value)
      .fieldIf(true, "null_mutable_if", null_mutable_value)
      .str(),
    "event=sample_event empty_string= empty_view= empty_literal= empty_if= null_mutable_cstr=<null> "
    "null_mutable_if=<null>");
}

TEST(LogEventTest, NullptrLiteralAndNullCStringRenderNull)
{
  const char * const null_cstr = nullptr;

  EXPECT_EQ(
    makeSampleEvent().field("null_literal", nullptr).field("null_cstr", null_cstr).str(),
    "event=sample_event null_literal=<null> null_cstr=<null>");
}

TEST(LogEventTest, FallbacksAreNeverQuotedEvenWhenTheyHoldUnsafeCharacters)
{
  const char * const null_value = nullptr;
  const std::optional<std::string> missing_name;
  const std::optional<std::string> empty_name = std::string{};
  const std::optional<std::string_view> empty_view_name = std::string_view{};
  const std::optional<const char *> null_cstr_name = null_value;

  EXPECT_EQ(
    makeSampleEvent()
      .fieldOr("empty_string", std::string{}, "a b=c")
      .fieldOr("empty_view", std::string_view{}, "a b=c")
      .fieldOr("empty_cstr", "", "a b=c")
      .fieldOr("null_cstr", null_value, "a b=c")
      .fieldOr("missing_optional", missing_name, "a b=c")
      .fieldOr("empty_optional", empty_name, "a b=c")
      .fieldOr("empty_optional_view", empty_view_name, "a b=c")
      .fieldOr("null_optional_cstr", null_cstr_name, "a b=c")
      .str(),
    "event=sample_event empty_string=a b=c empty_view=a b=c empty_cstr=a b=c null_cstr=a b=c "
    "missing_optional=a b=c empty_optional=a b=c empty_optional_view=a b=c null_optional_cstr=a b=c");
}

}  // namespace livekit_ros2_bridge

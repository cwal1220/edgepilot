// 작은 JSON 읽기(JsonValue): 모든 값 종류, 그리고 잘못된 문서를 위치와 함께 거부하는지.
#include "common/json_value.h"

#include <gtest/gtest.h>
#include <string>

namespace {

TEST(JsonValue, ParsesEveryKind) {
    JsonValue v;
    std::string error;
    ASSERT_TRUE(
        JsonValue::parse(R"( {"a": 1.5e2, "b": [true, false, null, -0.25], "c": {"d": "x"}, "e": []} )", &v, &error))
        << error;
    ASSERT_TRUE(v.is_object());
    EXPECT_DOUBLE_EQ(v.find("a")->number(), 150.0);
    const auto &b = v.find("b")->array();
    ASSERT_EQ(b.size(), 4U);
    EXPECT_TRUE(b[0].is_bool() && b[0].boolean());
    EXPECT_TRUE(b[1].is_bool() && !b[1].boolean());
    EXPECT_FALSE(b[2].is_bool() || b[2].is_number() || b[2].is_array() || b[2].is_object()) << "null";
    EXPECT_DOUBLE_EQ(b[3].number(), -0.25);
    EXPECT_NE(v.find("c")->find("d"), nullptr);
    EXPECT_TRUE(v.find("e")->is_array() && v.find("e")->array().empty());
    EXPECT_EQ(v.find("missing"), nullptr);
    EXPECT_EQ(b[0].find("a"), nullptr) << "객체가 아니면 find는 nullptr";
}

TEST(JsonValue, RejectsMalformedDocuments) {
    const char *bad[] = {"",   "{", "[1,]", "{\"a\" 1}", "{\"a\":}", "01",
                         "1.", "-", "tru",  "\"abc",     "[1] x",    "{\"a\":1,}"};
    for (const char *text : bad) {
        JsonValue v;
        std::string error;
        EXPECT_FALSE(JsonValue::parse(text, &v, &error)) << text;
        EXPECT_NE(error.find("at byte"), std::string::npos) << text << ": " << error;
    }
}

}  // namespace

#include <gtest/gtest.h>

#include "xcore_driver/input_config.h"

using namespace xcore;

namespace {

InputConfig Nx60i() {
  InputConfig c;
  c.gpio = {{"GPIO1", true, "stop", 10, "stop"},          {"GPIO5", true, "stop", 10, "stop"},
            {"GPIO10", true, "lift", 2500, "lift"},       {"GPIO11", true, "lift", 2500, "lift"},
            {"GPIO12", true, "collision", 500, "bumper_right"}, {"GPIO13", true, "collision", 500, "bumper_left"}};
  c.cover = {{"hall_mux", "om"}};
  return c;
}

}  // namespace

TEST(InputConfig, Json) {
  InputConfig c;
  c.gpio = {{"GPIO1", true, "stop", 10, "stop"}, {"GPIO7", false, "", 0, ""}};
  c.cover = {{"hall_mux", "om"}};
  EXPECT_EQ(InputConfigJson(c),
            "{\"gpio\":[{\"line\":\"GPIO1\",\"active\":\"high\",\"emergency\":{\"reason\":\"stop\",\"delay\":10}},"
            "{\"line\":\"GPIO7\",\"active\":\"low\"}],\"yf_cover_ui\":[{\"id\":\"hall_mux\",\"value\":\"om\"}]}");
  EXPECT_EQ(InputConfigJson(InputConfig{}), "{}");
}

TEST(InputConfig, IndicesFollowTheOrder) {
  auto map = InputMapOf(Nx60i());
  EXPECT_EQ(map.stop, (std::vector<int>{0, 1}));
  EXPECT_EQ(map.lift, (std::vector<int>{2, 3}));
  EXPECT_EQ(map.bumper_right, (std::vector<int>{4}));
  EXPECT_EQ(map.bumper_left, (std::vector<int>{5}));
}

TEST(InputConfig, Check) {
  EXPECT_FALSE(CheckInputConfig(Nx60i(), "YardForce"));
  InputConfig c = Nx60i();
  c.gpio[0].reason = "rain";
  EXPECT_TRUE(CheckInputConfig(c, "YardForce"));
  c = Nx60i();
  c.gpio[0].line = "GPIO\"1";
  EXPECT_TRUE(CheckInputConfig(c, "YardForce"));
  c = Nx60i();
  c.gpio[0].role = "button";
  EXPECT_TRUE(CheckInputConfig(c, "YardForce"));
  c = Nx60i();
  c.gpio.resize(30);
  EXPECT_TRUE(CheckInputConfig(c, "YardForce"));
}

TEST(InputConfig, NamedInputsJson) {
  InputConfig c;
  c.gpio = {{"GPIO10", false, "lift", 2500, "lift"}};
  c.named = {{"yf_cover_ui", "stop1", "stop", 10, "stop"}, {"yf_cover_ui", "button/2", "", 0, ""}};
  c.cover = {{"protocol", "om"}};
  EXPECT_EQ(InputConfigJson(c),
            "{\"gpio\":[{\"line\":\"GPIO10\",\"active\":\"low\",\"emergency\":{\"reason\":\"lift\",\"delay\":2500}}],"
            "\"yf_cover_ui\":[{\"channel\":\"stop1\",\"emergency\":{\"reason\":\"stop\",\"delay\":10}},"
            "{\"channel\":\"button\",\"button_id\":2},{\"id\":\"protocol\",\"value\":\"om\"}]}");
  InputConfig sabo;
  sabo.named = {{"sabo", "sensor/stop_top", "stop", 50, "stop"}, {"sabo", "button/home", "", 0, ""}};
  EXPECT_EQ(InputConfigJson(sabo),
            "{\"sabo\":[{\"type\":\"sensor\",\"id\":\"stop_top\",\"emergency\":{\"reason\":\"stop\",\"delay\":50}},"
            "{\"type\":\"button\",\"id\":\"home\"}]}");
  InputConfig worx;
  worx.named = {{"worx", "trapped1", "collision", 500, "bumper_left"}};
  EXPECT_EQ(InputConfigJson(worx),
            "{\"worx\":[{\"id\":\"trapped1\",\"emergency\":{\"reason\":\"collision\",\"delay\":500}}]}");
}

TEST(InputConfig, NamedIndicesCountSettingsAndFollowTheJson) {
  InputConfig c;
  c.gpio = {{"GPIO12", false, "stop", 10, "stop"}, {"GPIO13", false, "stop", 10, "stop"}};
  // Listed before the cover input, sent after it: the index follows the JSON.
  c.named = {{"yf_cover_ui", "lift", "lift", 2500, "lift"}, {"yf_cover_ui", "stop2", "stop", 10, "stop"}};
  c.cover = {{"hall_mux", "om"}};
  EXPECT_EQ(NamedIndices(c), (std::vector<int>{2, 3}));
  auto map = InputMapOf(c);
  EXPECT_EQ(map.stop, (std::vector<int>{0, 1, 3}));
  EXPECT_EQ(map.lift, (std::vector<int>{2}));
  InputConfig sabo;
  sabo.named = {{"sabo", "button/ok", "", 0, ""}, {"sabo", "sensor/lift_fl", "lift", 2500, "lift"}};
  EXPECT_EQ(NamedIndices(sabo), (std::vector<int>{0, 1}));
  EXPECT_EQ(InputMapOf(sabo).lift, (std::vector<int>{1}));
}

TEST(InputConfig, OnlyDriversTheVariantRegisters) {
  InputConfig cover;
  cover.named = {{"yf_cover_ui", "stop1", "stop", 10, "stop"}};
  EXPECT_FALSE(CheckInputConfig(cover, "YardForce"));
  EXPECT_FALSE(CheckInputConfig(cover, "YardForce-V4"));
  // The board would skip it without an index.
  EXPECT_TRUE(CheckInputConfig(cover, "Universal-7S"));
  EXPECT_TRUE(CheckInputConfig(cover, "Worx"));
  EXPECT_TRUE(CheckInputConfig(cover, "yardforce"));
  EXPECT_TRUE(CheckInputConfig(InputConfig{}, "xBot"));
  // Sabo registers no gpio driver.
  EXPECT_TRUE(CheckInputConfig(Nx60i(), "Sabo"));
  InputConfig sabo;
  sabo.named = {{"sabo", "sensor/lift_fr", "lift", 2500, "lift"}};
  EXPECT_FALSE(CheckInputConfig(sabo, "Sabo"));
  InputConfig settings;
  settings.cover = {{"hall_mux", "om"}};
  EXPECT_TRUE(CheckInputConfig(settings, "Husq310MKII"));
  for (const char* variant : {"Universal-5S", "Universal-8S", "Lyfco-E1600", "Husq310MKII"}) {
    InputConfig gpio;
    gpio.gpio = {{"GPIO1", true, "stop", 10, "stop"}};
    EXPECT_FALSE(CheckInputConfig(gpio, variant)) << variant;
  }
}

TEST(InputConfig, NamedIds) {
  const auto ok = [](const std::string& driver, const std::string& id, const char* variant) {
    InputConfig c;
    c.named = {{driver, id, "", 0, ""}};
    return !CheckInputConfig(c, variant);
  };
  for (const char* id : {"latch", "stop1", "stop2", "lift", "liftx", "button/0", "button/127"}) {
    EXPECT_TRUE(ok("yf_cover_ui", id, "YardForce")) << id;
  }
  for (const char* id : {"stop3", "button", "button/", "button/128", "button/-1", "button/1a", "button/0001", "rain"}) {
    EXPECT_FALSE(ok("yf_cover_ui", id, "YardForce")) << id;
  }
  EXPECT_TRUE(ok("sabo", "sensor/stop_rear", "Sabo"));
  EXPECT_TRUE(ok("sabo", "button/select", "Sabo"));
  EXPECT_FALSE(ok("sabo", "sensor/home", "Sabo"));
  EXPECT_FALSE(ok("sabo", "stop_top", "Sabo"));
  EXPECT_TRUE(ok("worx", "battery_cover", "Worx"));
  EXPECT_FALSE(ok("worx", "button/start", "Worx"));
  InputConfig c;
  c.named = {{"worx", "stop1", "rain", 10, ""}};
  EXPECT_TRUE(CheckInputConfig(c, "Worx"));
  c.named = {{"worx", "stop1", "stop", 10, "button"}};
  EXPECT_TRUE(CheckInputConfig(c, "Worx"));
}

TEST(InputConfig, CoverSettings) {
  const auto check = [](std::vector<CoverSetting> cover, std::vector<NamedInput> named = {}) {
    InputConfig c;
    c.cover = std::move(cover);
    c.named = std::move(named);
    return CheckInputConfig(c, "YardForce");
  };
  EXPECT_FALSE(check({{"hall_mux", "oem_idc"}, {"protocol", "om"}}));
  EXPECT_TRUE(check({{"hall_mux", "1"}}));
  EXPECT_TRUE(check({{"rain", "on"}}));
  EXPECT_FALSE(check({{"protocol", "oem"}}));
  // protocol oem switches the cover off: its stop would never switch.
  EXPECT_TRUE(check({{"protocol", "oem"}}, {{"yf_cover_ui", "stop1", "stop", 10, "stop"}}));
}

TEST(Heatshrink, LiteralBits) {
  // 'A' = 0x41: 1 0100 0001, then 'B' = 0x42: 1 0100 0010, padded with zeros.
  EXPECT_EQ(HeatshrinkLiterals("AB"), (Bytes{0xA0, 0xD0, 0x80}));
  EXPECT_TRUE(HeatshrinkLiterals("").empty());
  std::string json = InputConfigJson(Nx60i());
  Bytes stream = HeatshrinkLiterals(json);
  EXPECT_EQ(stream.size(), (json.size() * 9 + 7) / 8);
  EXPECT_LE(stream.size(), kMaxPayload - 8);
  EXPECT_EQ(HeatshrinkDecode(stream), json);
}

TEST(Heatshrink, DecodesBackReferences) {
  // "ab" as literals, then a reference 2 back with length 4: "ababab".
  Bytes stream{0xB0, 0xD8, 0x80, 0x11, 0x80};
  // 1 01100001 1 01100010 0 000000001 00011 and zero padding.
  EXPECT_EQ(HeatshrinkDecode(stream), "ababab");
  // A reference before the start.
  EXPECT_FALSE(HeatshrinkDecode(Bytes{0x00, 0x80, 0x00}));
}

TEST(Heatshrink, EncodeUsesBackReferences) {
  const std::string text = "abcabcabcabcabcabcabcabcabcabcabcabcabcabcabcabcabcabcabc-xyz";
  const Bytes stream = HeatshrinkEncode(text);
  EXPECT_LT(stream.size(), text.size() / 2);
  EXPECT_EQ(HeatshrinkDecode(stream), text);
  EXPECT_TRUE(HeatshrinkEncode("").empty());
  EXPECT_EQ(HeatshrinkEncode("AB"), HeatshrinkLiterals("AB"));
  // A run longer than one reference holds, and text further back than the window.
  std::string far = std::string(100, 'a') + "0123456789";
  for (int i = 0; i < 700; i++) far.push_back(static_cast<char>('A' + (i * 7 + i / 13) % 26));
  far += "0123456789";
  EXPECT_EQ(HeatshrinkDecode(HeatshrinkEncode(far)), far);
}

// Every stop and lift of the table makes the board itself latch, and in time.
TEST(InputConfig, SafetyInputs) {
  EXPECT_FALSE(CheckSafetyInputs(Nx60i()));
  const auto refused = [](size_t i, const char* reason, uint16_t delay_ms) {
    InputConfig c = Nx60i();
    c.gpio[i].reason = reason;
    c.gpio[i].delay_ms = delay_ms;
    return CheckSafetyInputs(c).has_value();
  };
  EXPECT_TRUE(refused(1, "", 10));
  EXPECT_TRUE(refused(1, "lift", 10));
  EXPECT_FALSE(refused(1, "stop", 100));
  EXPECT_TRUE(refused(1, "stop", 101));
  EXPECT_TRUE(refused(2, "", 2500));
  EXPECT_TRUE(refused(2, "stop", 10));
  EXPECT_TRUE(refused(2, "lift", 2501));
  // A bumper the board does not latch on stops the wheels through the driver.
  EXPECT_FALSE(refused(4, "", 0));
  for (const char* role : {"stop", "lift"}) {
    InputConfig c = Nx60i();
    for (auto& in : c.gpio) {
      if (in.role == role) in.role = "";
    }
    EXPECT_TRUE(CheckSafetyInputs(c)) << role;
  }
  EXPECT_TRUE(CheckSafetyInputs(InputConfig{}));
  InputConfig sabo;
  sabo.named = {{"sabo", "sensor/stop_top", "stop", 50, "stop"}, {"sabo", "sensor/lift_fl", "lift", 2500, "lift"}};
  EXPECT_FALSE(CheckSafetyInputs(sabo));
  sabo.named[0].delay_ms = 60000;
  EXPECT_TRUE(CheckSafetyInputs(sabo));
}

#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <map>
#include <sstream>

#include "xcore_driver/input_config.h"
#include "xcore_driver/schema.h"
#include "xcore_driver/services.h"
#include "xcore_driver/wire.h"

using namespace xcore;

TEST(Schema, ValueTypes) {
  auto d6 = ParseValueType("double[6]");
  ASSERT_TRUE(d6);
  EXPECT_EQ(d6->base, ValueType::Base::kF64);
  EXPECT_EQ(d6->count, 6u);
  EXPECT_EQ(d6->max_size(), 48u);
  EXPECT_EQ(ParseValueType("uint16_t")->max_size(), 2u);
  EXPECT_EQ(ParseValueType("char[25]")->max_size(), 25u);
  EXPECT_EQ(ParseValueType("blob")->base, ValueType::Base::kBlob);
  EXPECT_FALSE(ParseValueType("blob[3]"));
  EXPECT_FALSE(ParseValueType("double[]"));
  EXPECT_FALSE(ParseValueType("double[0]"));
  EXPECT_FALSE(ParseValueType("double[6"));
  EXPECT_FALSE(ParseValueType("[6]"));
  EXPECT_FALSE(ParseValueType("bool"));
  EXPECT_FALSE(ParseValueType(""));
  EXPECT_EQ(TypeText(*d6), "double[6]");
}

TEST(Schema, FitsType) {
  EXPECT_TRUE(FitsType(*ParseValueType("float"), 4));
  EXPECT_FALSE(FitsType(*ParseValueType("float"), 8));
  // Arrays may come shorter, in whole elements.
  EXPECT_TRUE(FitsType(*ParseValueType("uint8_t[255]"), 17));
  EXPECT_FALSE(FitsType(*ParseValueType("uint8_t[255]"), 256));
  EXPECT_TRUE(FitsType(*ParseValueType("double[6]"), 48));
  EXPECT_FALSE(FitsType(*ParseValueType("double[6]"), 47));
  EXPECT_TRUE(FitsType(*ParseValueType("blob"), 1000));
}

TEST(Schema, AnnouncementRoundTrip) {
  Announcement a;
  a.service_id = kDiffDriveService;
  a.ip = "172.16.78.150";
  a.port = 51234;
  a.description = ExpectedDiffDrive(1);
  auto bytes = EncodeAnnouncement(a);
  auto parsed = ParseAnnouncement(bytes.data(), bytes.size());
  ASSERT_TRUE(parsed);
  EXPECT_EQ(parsed->service_id, kDiffDriveService);
  EXPECT_EQ(parsed->ip, "172.16.78.150");
  EXPECT_EQ(parsed->port, 51234);
  EXPECT_TRUE(CheckDescription(ExpectedDiffDrive(1), parsed->description).empty());
}

TEST(Schema, EnumTypesResolveToTheirBase) {
  Cbor desc = Cbor::Map(
      {{Cbor::Text("type"), Cbor::Text("GpsService")},
       {Cbor::Text("version"), Cbor::Unsigned(1)},
       {Cbor::Text("registers"),
        Cbor::Array({Cbor::Map({{Cbor::Text("id"), Cbor::Unsigned(1)},
                                {Cbor::Text("name"), Cbor::Text("Protocol")},
                                {Cbor::Text("type"), Cbor::Text("ProtocolType")}})})},
       {Cbor::Text("enums"), Cbor::Array({Cbor::Map({{Cbor::Text("id"), Cbor::Text("ProtocolType")},
                                                     {Cbor::Text("base_type"), Cbor::Text("uint8_t")}})})}});
  auto parsed = ParseDescription(desc);
  ASSERT_TRUE(parsed);
  ASSERT_EQ(parsed->registers.size(), 1u);
  EXPECT_EQ(parsed->registers[0].type, *ParseValueType("uint8_t"));
  EXPECT_TRUE(parsed->inputs.empty());
}

TEST(Schema, RejectsIncompleteAnnouncements) {
  auto encode = [](Cbor c) { return EncodeCbor(c); };
  Cbor desc = DescriptionToCbor(ExpectedImu());
  Cbor endpoint = Cbor::Map({{Cbor::Text("ip"), Cbor::Text("172.16.78.150")}, {Cbor::Text("port"), Cbor::Unsigned(1)}});
  auto ok = encode(Cbor::Map({{Cbor::Text("sid"), Cbor::Unsigned(4)}, {Cbor::Text("endpoint"), endpoint},
                              {Cbor::Text("desc"), desc}}));
  EXPECT_TRUE(ParseAnnouncement(ok.data(), ok.size()));
  auto no_desc = encode(Cbor::Map({{Cbor::Text("sid"), Cbor::Unsigned(4)}, {Cbor::Text("endpoint"), endpoint}}));
  EXPECT_FALSE(ParseAnnouncement(no_desc.data(), no_desc.size()));
  auto bad_port = encode(Cbor::Map(
      {{Cbor::Text("sid"), Cbor::Unsigned(4)},
       {Cbor::Text("endpoint"), Cbor::Map({{Cbor::Text("ip"), Cbor::Text("x")}, {Cbor::Text("port"), Cbor::Unsigned(70000)}})},
       {Cbor::Text("desc"), desc}}));
  EXPECT_FALSE(ParseAnnouncement(bad_port.data(), bad_port.size()));
  auto bad_sid = encode(Cbor::Map({{Cbor::Text("sid"), Cbor::Integer(-1)}, {Cbor::Text("endpoint"), endpoint},
                                   {Cbor::Text("desc"), desc}}));
  EXPECT_FALSE(ParseAnnouncement(bad_sid.data(), bad_sid.size()));
  Cbor unknown_type = Cbor::Map({{Cbor::Text("type"), Cbor::Text("X")}, {Cbor::Text("version"), Cbor::Unsigned(1)},
                                 {Cbor::Text("outputs"), Cbor::Array({Cbor::Map({{Cbor::Text("id"), Cbor::Unsigned(0)},
                                                                                 {Cbor::Text("type"), Cbor::Text("Foo")}})})}});
  EXPECT_FALSE(ParseDescription(unknown_type));
  std::vector<uint8_t> garbage{0xa1, 0x63};
  EXPECT_FALSE(ParseAnnouncement(garbage.data(), garbage.size()));
}

TEST(Schema, CheckFindsDifferences) {
  ServiceDescription announced = ExpectedPower();
  EXPECT_TRUE(CheckDescription(ExpectedPower(), announced).empty());
  // Extra channels do not matter.
  announced.outputs.push_back({42, "extra", *ParseValueType("float")});
  EXPECT_TRUE(CheckDescription(ExpectedPower(), announced).empty());
  announced.outputs[0].type = *ParseValueType("double");
  announced.registers.pop_back();
  auto problems = CheckDescription(ExpectedPower(), announced);
  ASSERT_EQ(problems.size(), 2u);
  EXPECT_NE(problems[0].find("is double, expected float"), std::string::npos);
  EXPECT_NE(problems[1].find("missing"), std::string::npos);
  announced = ExpectedPower();
  announced.version = 2;
  problems = CheckDescription(ExpectedPower(), announced);
  ASSERT_EQ(problems.size(), 1u);
  EXPECT_EQ(problems[0], "service is PowerService v2, expected PowerService v1");
}

TEST(Schema, EveryClaimedServiceIsKnown) {
  for (uint16_t id : {kEmergencyService, kDiffDriveService, kMowerService, kImuService, kPowerService, kGpsService,
                      kInputService, kMetaService}) {
    ASSERT_NE(ExpectedFor(id), nullptr) << id;
  }
  EXPECT_EQ(ExpectedFor(kHighLevelService), nullptr);
  EXPECT_EQ(ExpectedFor(kBmsService), nullptr);
}

// The status of a motor as DiffDriveService 2 and MowerService 3 announce it: named values instead of a plain byte.
TEST(Services, NamedMotorStatusIsTheSameByte) {
  const auto announced = [](const ExpectedService& s, uint32_t version, std::initializer_list<uint16_t> ids,
                            const char* base) {
    std::vector<Cbor> outputs;
    for (const auto& c : s.outputs) {
      const bool named = std::find(ids.begin(), ids.end(), c.id) != ids.end();
      outputs.push_back(Cbor::Map({{Cbor::Text("id"), Cbor::Unsigned(c.id)},
                                   {Cbor::Text("type"), Cbor::Text(named ? "EscStatus" : TypeText(c.type))}}));
    }
    ServiceDescription rest = s;
    rest.outputs.clear();
    Cbor desc = DescriptionToCbor(rest);
    std::vector<std::pair<Cbor, Cbor>> fields = {
        {Cbor::Text("type"), *desc.Find("type")},
        {Cbor::Text("version"), Cbor::Unsigned(version)},
        {Cbor::Text("inputs"), *desc.Find("inputs")},
        {Cbor::Text("registers"), *desc.Find("registers")},
        {Cbor::Text("outputs"), Cbor::Array(outputs)},
        {Cbor::Text("enums"), Cbor::Array({Cbor::Map({{Cbor::Text("id"), Cbor::Text("EscStatus")},
                                                      {Cbor::Text("base_type"), Cbor::Text(base)}})})}};
    return ParseDescription(Cbor::Map(fields));
  };
  const auto drive =
      announced(ExpectedDiffDrive(1), 2, {diff_drive::kOutLeftStatus, diff_drive::kOutRightStatus}, "uint8_t");
  ASSERT_TRUE(drive);
  EXPECT_TRUE(CheckDescription(*ExpectedFor(kDiffDriveService, 2), *drive).empty());
  const auto mower = announced(ExpectedMower(2), 3, {mower::kOutStatus}, "uint8_t");
  ASSERT_TRUE(mower);
  EXPECT_TRUE(CheckDescription(*ExpectedFor(kMowerService, 3), *mower).empty());
  // Values of another size are another service.
  const auto wide = announced(ExpectedMower(2), 3, {mower::kOutStatus}, "uint16_t");
  ASSERT_TRUE(wide);
  EXPECT_FALSE(CheckDescription(*ExpectedFor(kMowerService, 3), *wide).empty());
}

// config/board_services, which the updater compares with the board before it stops OpenMower, names every service the
// driver needs with just the versions it takes.
TEST(Services, BoardServicesNamesWhatTheDriverTakes) {
  std::ifstream file(BOARD_SERVICES);
  std::string line;
  ASSERT_TRUE(std::getline(file, line)) << BOARD_SERVICES;
  std::map<std::string, std::string> named;
  std::istringstream words(line);
  for (std::string word; words >> word;) {
    const auto colon = word.find(':');
    ASSERT_NE(colon, std::string::npos) << word;
    EXPECT_TRUE(named.emplace(word.substr(0, colon), word.substr(colon + 1)).second) << word;
  }
  std::string more;
  EXPECT_FALSE(std::getline(file, more)) << "one line, it becomes a label";

  std::map<std::string, std::string> taken;
  for (uint16_t id = 0; id < 100; id++) {
    // The mower drives without these two.
    if (id == kFileService || id == kSoundService || !ExpectedFor(id)) continue;
    std::string versions;
    for (uint32_t version = 1; version < 100; version++) {
      ServiceDescription announced = *ExpectedFor(id, version);
      announced.version = version;
      if (CheckDescription(*ExpectedFor(id, version), announced).empty()) {
        versions += (versions.empty() ? "" : ",") + std::to_string(version);
      }
    }
    taken[ExpectedFor(id)->type] = versions;
  }
  EXPECT_EQ(named, taken);
}

TEST(Services, FileAndSoundInBothVersions) {
  for (uint32_t version : {1u, 2u}) {
    EXPECT_EQ(ExpectedFor(kFileService, version)->version, version);
    EXPECT_EQ(ExpectedFor(kSoundService, version)->version, version);
    EXPECT_TRUE(CheckDescription(*ExpectedFor(kSoundService, version), ExpectedSound(version)).empty());
  }
  // The volume is a signed byte from version 2 on.
  EXPECT_FALSE(CheckDescription(ExpectedSound(1), ExpectedSound(2)).empty());
  ServiceDescription newer = ExpectedFile(2);
  newer.version = 3;
  EXPECT_FALSE(CheckDescription(*ExpectedFor(kFileService, 3), newer).empty());
}

TEST(Services, QuietSoundsFitOneConfiguration) {
  for (uint32_t version : {1u, 2u}) {
    const std::string json = QuietSoundsJson(version);
    EXPECT_EQ(json.find("BOOT_PING"), std::string::npos);
    EXPECT_NE(json.find("\"EMERGENCY\":{\"type\":\"TONE\",\"volume\":0,"), std::string::npos);
    const Bytes stream = HeatshrinkEncode(json);
    EXPECT_EQ(HeatshrinkDecode(stream), json);
    // One datagram with its section header, with room to spare.
    EXPECT_LT(stream.size(), kMaxPayload / 2);
  }
  EXPECT_NE(QuietSoundsJson(2).find("AUTONOMOUS_NOTICE"), std::string::npos);
  EXPECT_EQ(QuietSoundsJson(1).find("AUTONOMOUS_NOTICE"), std::string::npos);
  EXPECT_TRUE(QuietSoundsJson(3).empty());
}

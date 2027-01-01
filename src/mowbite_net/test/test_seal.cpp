#include <gtest/gtest.h>

#include <set>

#include "mowbite_net/seal.h"

using namespace mowbite_net;

TEST(Seal, OpensOnlyWithItsKeyAndUnchanged) {
  const std::string key = RandomBytes(kKeyBytes);
  const std::string text = std::string("a report\0 of an alarm", 21);
  const std::string box = Seal(key, text);
  EXPECT_EQ(box.size(), kNonceBytes + text.size() + kTagBytes);
  EXPECT_EQ(box.find("report"), std::string::npos);
  EXPECT_EQ(Unseal(key, box), text);
  EXPECT_EQ(Unseal(key, Seal(key, "")), "");
  EXPECT_EQ(Unseal(RandomBytes(kKeyBytes), box), std::nullopt);
  for (const size_t at : {size_t{0}, kNonceBytes, box.size() - 1}) {
    std::string changed = box;
    changed[at] = static_cast<char>(changed[at] ^ 1);
    EXPECT_EQ(Unseal(key, changed), std::nullopt) << at;
  }
  EXPECT_EQ(Unseal(key, box.substr(0, 20)), std::nullopt);
  EXPECT_EQ(Unseal("short", box), std::nullopt);
  EXPECT_THROW(Seal("short", text), std::invalid_argument);
}

// Test case 15 of the GCM specification without additional data, so that a phone with another library reads it.
TEST(Seal, IsAes256Gcm) {
  const auto hex = [](const std::string& digits) {
    std::string bytes;
    for (size_t i = 0; i < digits.size(); i += 2) {
      bytes += static_cast<char>(std::stoi(digits.substr(i, 2), nullptr, 16));
    }
    return bytes;
  };
  const std::string key = hex("feffe9928665731c6d6a8f9467308308feffe9928665731c6d6a8f9467308308");
  const std::string box = hex("cafebabefacedbaddecaf888"
                              "522dc1f099567d07f47f37a32a84427d643a8cdcbfe5c0c97598a2bd2555d1aa"
                              "8cb08e48590dbb3da7b08b1056828838c5f61e6393ba7a0abcc9f662898015ad"
                              "b094dac5d93471bdec1a502270e3cc6c");
  EXPECT_EQ(Unseal(key, box), hex("d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a72"
                                  "1c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b391aafd255"));
}

TEST(Seal, ANonceIsNeverUsedTwice) {
  const std::string key = RandomBytes(kKeyBytes);
  std::set<std::string> nonces;
  for (int i = 0; i < 1000; ++i) nonces.insert(Seal(key, "x").substr(0, kNonceBytes));
  EXPECT_EQ(nonces.size(), 1000u);
}

TEST(Seal, Base64BothWays) {
  EXPECT_EQ(Base64(""), "");
  EXPECT_EQ(Base64("f"), "Zg==");
  EXPECT_EQ(Base64("fo"), "Zm8=");
  EXPECT_EQ(Base64("foo"), "Zm9v");
  EXPECT_EQ(FromBase64("Zg=="), "f");
  EXPECT_EQ(FromBase64("Zm8="), "fo");
  EXPECT_EQ(FromBase64("Zm9v"), "foo");
  const std::string bytes = RandomBytes(100);
  EXPECT_EQ(FromBase64(Base64(bytes)), bytes);
  for (const char* bad : {"", "Zg", "Zg=", "Zh==", "Z===", "====", "Zm9v\n", " Zm9v   ", "Zm9-"}) {
    EXPECT_EQ(FromBase64(bad), std::nullopt) << bad;
  }
}

TEST(Seal, ARandomNameFitsATopicAndALink) {
  const std::string name = RandomName(24);
  EXPECT_EQ(name.size(), 32u);
  const std::string allowed = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
  EXPECT_EQ(name.find_first_not_of(allowed), std::string::npos);
  EXPECT_NE(name, RandomName(24));
  EXPECT_EQ(RandomName(16).size(), 22u);
}

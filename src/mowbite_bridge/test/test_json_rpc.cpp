#include <gtest/gtest.h>

#include <chrono>
#include <vector>

#include "mowbite_bridge/json_rpc.h"

using namespace mowbite_bridge;

namespace {

Json ErrorOf(const std::string& payload) {
  const RpcReading r = ReadRequest(payload);
  EXPECT_EQ(r.kind, RpcReading::Kind::kError) << payload;
  return Json::parse(r.reply);
}

}  // namespace

// B7
TEST(ReadRequest, Call) {
  const RpcReading r = ReadRequest(R"({"jsonrpc":"2.0","method":"map.replace","params":[{"areas":[]}],"id":"7"})");
  ASSERT_EQ(r.kind, RpcReading::Kind::kCall);
  EXPECT_EQ(r.call.method, "map.replace");
  EXPECT_EQ(r.call.id, "7");
  EXPECT_TRUE(r.call.params.is_array());
}

TEST(ReadRequest, WithoutIdOrParams) {
  const RpcReading r = ReadRequest(R"({"jsonrpc":"2.0","method":"rpc.ping"})");
  ASSERT_EQ(r.kind, RpcReading::Kind::kCall);
  EXPECT_TRUE(r.call.id.is_null());
  EXPECT_TRUE(r.call.params.is_null());
  // params of any kind reach the method.
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"rpc.ping","params":"x","id":"n3"})").kind,
            RpcReading::Kind::kCall);
}

TEST(ReadRequest, ParseErrors) {
  for (const std::string bad : {"{broken", "", "1e400", R"({"jsonrpc":"2.0","method":"x","id":"1","params":[1e400]})",
                                "{\"jsonrpc\":\"2.0\",\"method\":\"no.such\xe4\",\"id\":\"1\"}"}) {
    const Json e = ErrorOf(bad);
    EXPECT_EQ(e["error"]["code"], kParseError) << bad;
    EXPECT_EQ(e["error"]["message"], "Could not parse request JSON");
    EXPECT_TRUE(e["id"].is_null());
  }
}

TEST(ReadRequest, InvalidRequests) {
  const auto check = [](const std::string& payload, const std::string& message, const Json& id) {
    const Json e = ErrorOf(payload);
    EXPECT_EQ(e["jsonrpc"], "2.0");
    EXPECT_EQ(e["error"]["code"], kInvalidRequest) << payload;
    EXPECT_EQ(e["error"]["message"], message) << payload;
    EXPECT_EQ(e["id"], id) << payload;
    EXPECT_FALSE(e["error"].contains("data"));
  };
  check(R"([{"jsonrpc":"2.0","method":"rpc.ping","id":"b1"}])", "Request is not a JSON object", nullptr);
  check("\"text\"", "Request is not a JSON object", nullptr);
  check(R"({"method":"rpc.ping","id":"n1"})", "Invalid JSON-RPC version", nullptr);
  check(R"({"jsonrpc":"1.0","method":"rpc.ping","id":"n1"})", "Invalid JSON-RPC version", nullptr);
  check(R"({"jsonrpc":"2.0","method":7,"id":"n2"})", "Method is not a string", "n2");
  check(R"({"jsonrpc":"2.0","id":"d3"})", "Method is not a string", "d3");
  check(R"({"jsonrpc":"2.0","method":"x","id":"1","params":)" + std::string(200, '[') + std::string(200, ']') + "}",
        "Request is nested too deep", nullptr);
  // An object too wide to parse in time refuses at once (os08-bridge-a F1: 100 000 members took 18 s).
  std::string wide = R"({"jsonrpc":"2.0","method":"x","id":"w1","params":{)";
  for (int i = 0; i < 100000; ++i) wide += (i ? ",\"k" : "\"k") + std::to_string(i) + "\":0";
  wide += "}}";
  const auto started = std::chrono::steady_clock::now();
  check(wide, "Request has objects with too many members", nullptr);
  EXPECT_LT(std::chrono::steady_clock::now() - started, std::chrono::seconds(1));
}

// Many objects, each as wide as one alone may be, refuse at once as well.
TEST(ReadRequest, ManyWideObjectsTogether) {
  std::string wide = "{";
  for (int i = 0; i < 4000; ++i) wide += (i ? ",\"k" : "\"k") + std::to_string(i) + "\":0";
  wide += "}";
  const auto request = [&](int objects) {
    std::string params = "[";
    for (int i = 0; i < objects; ++i) params += (i ? "," : "") + wide;
    return R"({"jsonrpc":"2.0","method":"x","id":"w1","params":)" + params + "]}";
  };
  EXPECT_EQ(ReadRequest(request(1)).kind, RpcReading::Kind::kCall);
  const std::string many = request(100);
  const auto started = std::chrono::steady_clock::now();
  EXPECT_EQ(ErrorOf(many)["error"]["code"], kInvalidRequest);
  EXPECT_LT(std::chrono::steady_clock::now() - started, std::chrono::seconds(1));
  // A map of 60 000 points stays a request.
  std::string points = "[";
  for (int i = 0; i < 60000; ++i) points += (i ? "," : "") + std::string(R"({"x":1.25,"y":2.5})");
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"map.replace","id":"m","params":)" + points + "]}").kind,
            RpcReading::Kind::kCall);
}

// No ROS string can carry one.
TEST(ReadRequest, ANulByteInTheParametersIsRefused) {
  for (const std::string params : {R"({"a\u0000b":1})", R"({"a":"\u0000"})", R"([[{"x":{"y\u0000":[]}}]])",
                                   R"([1,"a\u0000"])", R"("\u0000")"}) {
    const Json e = ErrorOf(R"({"jsonrpc":"2.0","method":"x","id":"7","params":)" + params + "}");
    EXPECT_EQ(e["error"]["code"], kInvalidParams) << params;
    EXPECT_EQ(e["id"], "7");
  }
  // Six characters of text are none.
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"x","id":"7","params":{"a\\u0000b":"\\u0000"}})").kind,
            RpcReading::Kind::kCall);
}

// Any JSON value is an id, kept as it came for the answer.
TEST(ReadRequest, IdsOfAnyType) {
  const std::vector<Json> ids = {Json(5), Json(2.5), Json(true), Json{{"a", 1}}, Json::array({1, "x"}),
                                 Json(std::string("t\0x", 3))};
  for (const Json& id : ids) {
    const RpcReading r = ReadRequest(Json{{"jsonrpc", "2.0"}, {"method", "rpc.ping"}, {"id", id}}.dump());
    EXPECT_EQ(r.kind, RpcReading::Kind::kCall) << id.dump();
    EXPECT_EQ(r.call.id, id);
  }
}

TEST(ReadRequest, MetaAndExtAreNeverAnswered) {
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"meta.version","id":"1"})").kind, RpcReading::Kind::kSilent);
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"ext.anything","id":"1"})").kind, RpcReading::Kind::kSilent);
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"meta.x","id":5})").kind, RpcReading::Kind::kSilent);
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"metadata","id":"1"})").kind, RpcReading::Kind::kCall);
}

TEST(ReadRequest, DeepButAllowedNesting) {
  const std::string params = std::string(kMaxRequestDepth - 1, '[') + std::string(kMaxRequestDepth - 1, ']');
  EXPECT_EQ(ReadRequest(R"({"jsonrpc":"2.0","method":"x","id":"1","params":)" + params + "}").kind,
            RpcReading::Kind::kCall);
}

// B10
TEST(Replies, Result) {
  EXPECT_EQ(ResultReply("p1", "pong"), R"({"jsonrpc":"2.0","result":"pong","id":"p1"})");
  EXPECT_EQ(ResultReply(nullptr, "pong"), R"({"jsonrpc":"2.0","result":"pong","id":null})");
}

TEST(Replies, ResultOfJsonAsTheSameValueParsed) {
  const Json value = {{"b", 1}, {"a", {"x", nullptr}}};
  const Json id = std::string("i\xff\0", 3);
  EXPECT_EQ(ResultReplyOfJson(id, value.dump()), ResultReply(id, value));
  EXPECT_EQ(Json::parse(ResultReply(id, value))["result"], value);
}

TEST(Replies, ResultFromNodeText) {
  const Json ok = Json::parse(ResultReplyFromText("9", R"({"b":1,"a":2})"));
  EXPECT_EQ(ok["result"].dump(), R"({"b":1,"a":2})");
  EXPECT_EQ(ok["id"], "9");
  const Json bad = Json::parse(ResultReplyFromText("9", "{broken"));
  EXPECT_EQ(bad["error"]["code"], kInternalError);
  EXPECT_NE(bad["error"]["message"].get<std::string>().find("parse error"), std::string::npos);
  EXPECT_EQ(Json::parse(ResultReplyFromText("9", ""))["error"]["code"], kInternalError);
}

TEST(Replies, ErrorWithAndWithoutData) {
  const Json refused = Json::parse(ErrorReply("7", kInvalidRequest, "No docking station",
                                              Json{{"reason", "NO_DOCK"}, {"message", "No docking station"}}));
  EXPECT_EQ(refused["error"]["code"], kInvalidRequest);
  EXPECT_EQ(refused["error"]["data"]["reason"], "NO_DOCK");
  EXPECT_FALSE(Json::parse(ErrorReply("7", kInvalidRequest, "busy"))["error"].contains("data"));
  EXPECT_EQ(ErrorReply("u1", kMethodNotFound, "Method \"x\" not found"),
            R"({"jsonrpc":"2.0","error":{"code":-32601,"message":"Method \"x\" not found"},"id":"u1"})");
}

TEST(Replies, BytesThatAreNotUtf8BecomeReplacements) {
  const Json error = Json::parse(ErrorReply(Json("i\xff"), kInvalidParams, "caster Gr\xe4" "fin"));
  EXPECT_EQ(error["error"]["message"], "caster Gr\xef\xbf\xbd" "fin");
  EXPECT_EQ(error["id"], "i\xef\xbf\xbd");
  EXPECT_EQ(Json::parse(ResultReply(Json("i\xff"), "x"))["id"], "i\xef\xbf\xbd");
  // The parser's words quote the bytes it read last.
  const Json bad = Json::parse(ResultReplyFromText("9", "{\"a\": \"Gr\xe4" "fin\"}"));
  EXPECT_EQ(bad["error"]["code"], kInternalError);
  EXPECT_NE(bad["error"]["message"].get<std::string>().find("Gr\xef\xbf\xbd"), std::string::npos)
      << bad["error"]["message"];
}

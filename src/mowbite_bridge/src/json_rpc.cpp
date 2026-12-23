#include "mowbite_bridge/json_rpc.h"

#include "mowbite_bridge/text.h"

namespace mowbite_bridge {

namespace {

std::string Dump(const Json& j) {
  return j.dump(-1, ' ', false, Json::error_handler_t::replace);
}

RpcReading Refuse(const Json& id, int code, const std::string& message) {
  RpcReading reading;
  reading.kind = RpcReading::Kind::kError;
  reading.reply = ErrorReply(id, code, message);
  reading.call.id = id;
  return reading;
}

// A NUL byte in a name or text, at any depth.
bool HasNul(const Json& j) {
  if (j.is_string()) return j.get_ref<const std::string&>().find('\0') != std::string::npos;
  if (j.is_object()) {
    for (const auto& [name, value] : j.items()) {
      if (name.find('\0') != std::string::npos || HasNul(value)) return true;
    }
  } else if (j.is_array()) {
    for (const Json& value : j) {
      if (HasNul(value)) return true;
    }
  }
  return false;
}

bool StartsWith(const std::string& text, const char* prefix) {
  return text.rfind(prefix, 0) == 0;
}

}  // namespace

RpcReading ReadRequest(std::string_view payload) {
  if (NestingDepth(payload) > kMaxRequestDepth) {
    return Refuse(nullptr, kInvalidRequest, "Request is nested too deep");
  }
  if (MemberCost(payload) > kMaxMemberCost) {
    return Refuse(nullptr, kInvalidRequest, "Request has objects with too many members");
  }
  const Json request = Json::parse(payload.begin(), payload.end(), nullptr, false);
  if (request.is_discarded()) return Refuse(nullptr, kParseError, "Could not parse request JSON");
  if (!request.is_object()) return Refuse(nullptr, kInvalidRequest, "Request is not a JSON object");
  const auto version = request.find("jsonrpc");
  if (version == request.end() || *version != "2.0") {
    return Refuse(nullptr, kInvalidRequest, "Invalid JSON-RPC version");
  }
  const Json id = request.value("id", Json());
  const auto method = request.find("method");
  if (method == request.end() || !method->is_string()) {
    return Refuse(id, kInvalidRequest, "Method is not a string");
  }
  RpcReading reading;
  reading.call.method = method->get<std::string>();
  if (StartsWith(reading.call.method, "meta.") || StartsWith(reading.call.method, "ext.")) return reading;
  const auto params = request.find("params");
  // The nodes put names and values of the parameters into ROS strings, which cannot carry one.
  if (params != request.end() && HasNul(*params)) return Refuse(id, kInvalidParams, "The parameters hold a NUL byte");
  reading.kind = RpcReading::Kind::kCall;
  if (params != request.end()) reading.call.params = *params;
  reading.call.id = id;
  return reading;
}

std::string ResultReply(const Json& id, const Json& result) {
  return ResultReplyOfJson(id, Dump(result));
}

std::string ResultReplyOfJson(const Json& id, std::string_view result) {
  std::string reply = R"({"jsonrpc":"2.0","result":)";
  reply.append(result).append(R"(,"id":)").append(Dump(id)).append("}");
  return reply;
}

std::string ResultReplyFromText(const Json& id, std::string_view result) {
  if (NestingDepth(result) > kMaxRequestDepth * 4) {
    return ErrorReply(id, kInternalError, "The result is nested too deep");
  }
  try {
    return ResultReply(id, Json::parse(result.begin(), result.end()));
  } catch (const Json::exception& e) {
    return ErrorReply(id, kInternalError, CleanUtf8(e.what()));
  }
}

std::string ErrorReply(const Json& id, int code, std::string_view message, const Json& data) {
  Json error = {{"code", code}, {"message", CleanUtf8(message)}};
  if (!data.is_null()) error["data"] = data;
  return Dump(Json{{"jsonrpc", "2.0"}, {"error", error}, {"id", id}});
}

std::string AskedName(const Json& params, const char* key, bool (*valid)(const std::string&)) {
  if (params.is_null() || ((params.is_object() || params.is_array()) && params.empty())) return "";
  const Json* name = nullptr;
  if (params.is_object() && params.size() == 1 && params.contains(key)) name = &params[key];
  if (params.is_array() && params.size() == 1) name = &params[0];
  if (!name || !name->is_string() || !valid(name->get<std::string>())) return "-";
  return name->get<std::string>();
}

}  // namespace mowbite_bridge

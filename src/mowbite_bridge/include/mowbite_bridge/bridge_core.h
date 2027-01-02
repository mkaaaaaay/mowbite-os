#ifndef MOWBITE_BRIDGE_BRIDGE_CORE_H
#define MOWBITE_BRIDGE_BRIDGE_CORE_H

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "mowbite_bridge/app_json.h"
#include "mowbite_bridge/json_rpc.h"
#include "mowbite_bridge/marks.h"
#include "mowbite_bridge/method_table.h"
#include "mowbite_bridge/param_table.h"
#include "mowbite_bridge/warn_log.h"

namespace mowbite_bridge {

// Prefix of the ids of calls between nodes on bridge/rpc/request (e.g. the calibration asking the planner).
constexpr char kInternalCall[] = "os/";
// The MQTT topic of the app's calls.
inline constexpr char kRequestTopic[] = "rpc/request";
// The branch of each account of the app (d-<id>): rpc/app/<account>/request, answers on rpc/app/<account>/response
// or under it; only the app methods go there, and only while the login has a password. The broker lets only that
// account write and read there (ACL of mowbite-host), so the account in the topic is who sent it.
inline constexpr char kAppPrefix[] = "rpc/app/";
inline constexpr char kAppRequestFilter[] = "rpc/app/+/request";
// From away, over the listener of the tunnel: rpc/remote/<client>/request, answers on rpc/remote/<client>/response or
// …/response/<token>. <client> is the account once the login has a password, else the client id; the broker lets each
// write and read only its own (mowbite-host). Without what HomeOnly() of the catalog names.
inline constexpr char kRemotePrefix[] = "rpc/remote/";
inline constexpr char kRemoteRequestFilter[] = "rpc/remote/+/request";
// The calls from away for methods of mowbite-host: {request, response_topic}, the correlation data as a property.
inline constexpr char kHostRemoteTopic[] = "mowbite/host/remote/request";

// A call forwarded to a node waits this long for its answer, at most this many at once; ids of a call longer than this
// as JSON are refused.
constexpr double kCallWaitS = 900;
constexpr std::size_t kMaxOpenCalls = 512;
constexpr std::size_t kMaxIdBytes = 1024;
// Correlation data of an MQTT 5 request longer than this is refused.
constexpr std::size_t kMaxCorrelationBytes = 1024;
// Changes of rpc.methods are collected this long from the first one, then told in one METHODS_CHANGED.
constexpr double kMethodsCollectS = 1.0;
// A publisher of methods or sensors the graph lacks in this many checks in a row is gone.
constexpr int kProviderChecks = 2;
// Retained {"online": true|false} of the bridge; false is also its last will. robot_state is old while it says false.
constexpr char kBridgeStatusTopic[] = "mowbite/bridge/status";
// Retained by mowbite-host: {online, methods, ...}; the bridge stays silent on its methods while it is online.
constexpr char kHostStatusTopic[] = "mowbite/host/status";

// The stop that needs no login, writable for anyone at the broker: {"client": "<id>"} with an id of 1 to 64 of
// A-Z, a-z, 0-9, '.', '_' and '-'; the answer goes to kStopTopic/response/<id>. Any other text stops without answer.
constexpr char kStopTopic[] = "mowbite/stop";
// The login (FP56), all from mowbite-host: its retained status ({state, confirm, ...}); calls it sends here are run as
// confirmed (only the internal accounts may write once the login is armed); events of the login to send on.
constexpr char kAuthStatusTopic[] = "mowbite/auth/status";
constexpr char kConfirmedTopic[] = "mowbite/host/confirmed";
constexpr char kHostEventTopic[] = "mowbite/host/event";
// Retained by the host: {"interface": "usb0"} while NTRIP goes over the modem, else null.
constexpr char kHostRouteTopic[] = "mowbite/host/route";
// Retained by the host on a mower with a modem: {"route": data over the modem now, "live_cellular": the live picture
// may go over it}, the fields of host.cellular_get.
constexpr char kHostCellularTopic[] = "mowbite/host/cellular";
// The error code of a call that goes only in the box of a confirmation once the login has a password.
constexpr int kConfirmNeeded = -32001;
// Stops sent to mowbite_safety and not answered yet at most; more are dropped.
constexpr std::size_t kMaxOpenStops = 16;

std::string BridgeStatusText(bool online);

struct MqttMessage {
  std::string topic;
  std::string payload;
  bool retain = false;
  int qos = 0;
  // MQTT 5 correlation data of the request this answers, sent back unchanged.
  std::optional<std::string> correlation;
};

// The MQTT 5 properties of a request that say where its answer goes; both empty over 3.1.1.
struct ResponseRoute {
  std::optional<std::string> topic;
  std::optional<std::string> correlation;
};

// The client id of a mowbite/stop, none for any other text.
std::optional<std::string> ReadStop(std::string_view payload);

// True for rpc/response/<token> with a token of 1 to 64 of A-Z, a-z, 0-9, '.', '_' and '-'.
bool ValidResponseTopic(std::string_view topic);
// The account of rpc/app/<account>/request: d- and ten of a-z and 0-9; none for any other topic.
std::optional<std::string> AppAccount(std::string_view topic);
// The client of rpc/remote/<client>/request: 1 to 64 of A-Z, a-z, 0-9, '.', '_' and '-'; none for any other topic.
std::optional<std::string> RemoteClient(std::string_view topic);

// The MQTT version the bridge connects with: 5 until the broker refuses that protocol, then 3 (3.1.1) for as long as
// the process runs.
class MqttVersion {
 public:
  enum class Failure {
    // No TCP connection to the broker, or a refusal for another reason: try again with the same version.
    kNetwork,
    // A CONNACK refusing the protocol: 1 of 3.1.1 or 0x84 of 5.
    kRefused,
    // The broker took the TCP connection and ended it before any CONNACK.
    kDropped,
  };

  // From the return code of the failed connect and whether the broker takes TCP connections right after.
  static Failure Classify(int return_code, bool broker_reachable);

  int version() const {
    return version_;
  }
  // True when this failure switches to 3: a refusal at once, an end before the CONNACK the second time in a row.
  bool OnFailure(Failure failure);
  void OnConnected();

 private:
  int version_ = 5;
  int dropped_ = 0;
};

// When the next connect attempt is due: one per spacing, on the steady clock so a wall clock set back stops nothing.
class ConnectRetry {
 public:
  explicit ConnectRetry(std::chrono::steady_clock::duration spacing) : spacing_(spacing) {}

  // True when an attempt is due at now; it counts as made then.
  bool Due(std::chrono::steady_clock::time_point now) {
    if (last_ && now - *last_ < spacing_) return false;
    last_ = now;
    return true;
  }
  // The next attempt is due at once.
  void Now() {
    last_.reset();
  }

 private:
  std::chrono::steady_clock::duration spacing_;
  std::optional<std::chrono::steady_clock::time_point> last_;
};

// A call for the nodes on bridge/rpc/request: params as JSON text ("" without), id "" without.
struct RpcForward {
  std::string method;
  std::string params;
  std::string id;
  // The token of the response topic and the account of the app's branch, as in RpcRequest.msg.
  std::string client;
  std::string account;
  // It came over rpc/remote.
  bool remote = false;
  // latch_count of the robot_state whose mark it gave back; unset without one.
  std::optional<uint32_t> latch_count;
};

struct LogLine {
  int level = kLogInfo;
  std::string text;
};

// Everything the node is to send since the last Take.
struct Outbox {
  std::vector<MqttMessage> mqtt;
  std::vector<std::string> actions;
  std::vector<Teleop> teleop;
  std::vector<RpcForward> requests;
  std::vector<LogLine> logs;
  // Client ids of stops for safety/stop.
  std::vector<std::string> stops;
  // The interface NTRIP binds to for host/route, empty for none; unset while nothing new came.
  std::optional<std::string> host_route;
  // host/cellular: {route, live_cellular} as booleans, false for anything else; unset while nothing new came.
  std::optional<std::string> host_cellular;
  // host/updated: updates_open of the host is false, nothing is left to install; unset while nothing changed.
  std::optional<bool> host_updated;
  // host/event: the events of the host as they went out on events/json.
  std::vector<std::string> host_events;
  // bridge/app_access: {online, login, revoked}, unset while nothing changed (AppAccess).
  std::optional<std::string> app_access;
  // bridge/app_seen: an open app called rpc.ping.
  bool app_seen = false;
};

// What the nodes need to end what only an account of the app may do (talk.*): whether the bridge is connected to the
// broker, whether the login has a password, and the accounts of the app taken back since the start, the newest
// kMaxRevoked.
constexpr std::size_t kMaxRevoked = 16;

// The answer of safety/stop.
struct StopAnswer {
  bool stopped = false;
  bool at_rest = false;
  bool first = false;
  std::string message;
};

struct BridgeConfig {
  std::string software_version;
  std::string params_json = "{}";
  // native, compose or empty (unknown) for system.info.update_path.
  std::string update_path = "";
  // Monotonic seconds for the open calls; the steady clock without one.
  std::function<double()> clock = nullptr;
  // Sensor ids, /ll/board and the log line of emergency reasons as the app of OpenMower knows them (compat.h).
  bool openmower_names = true;
  // The note of the last way back of the data for system.info.data_rollback, read at each call; null without one.
  std::function<Json()> data_rollback = nullptr;
  // The run in the marks of robot_state, a random one without (marks.h).
  std::string run = "";
};

// The bridge between the nodes and MQTT without ROS or MQTT client; retained texts are resent after every connect.
class BridgeCore {
 public:
  using LocalMethod = std::function<Json(const Json& params)>;
  using EventSink = std::function<void(const Json& event)>;

  explicit BridgeCore(BridgeConfig config);

  // The topics to subscribe to after every connect, the status of the host among them.
  static const std::vector<std::string>& CommandTopics();

  // A method answered in the bridge; it may throw RpcFailure, or std::invalid_argument for -32602.
  void AddLocalMethod(const std::string& name, LocalMethod method);
  // For a local method while it runs: whether it was asked for over rpc/remote.
  bool AskedFromAway() const {
    return asked_from_away_;
  }
  // Gets every event that goes to events/json, for the history and the track.
  void SetEventSink(EventSink sink);

  // BOOTED into the sink now and live after the first connect, with the same id.
  void Start(double t);
  // SHUTDOWN live and into the sink, the status of the bridge offline.
  void Stop(double t);
  // mqtt_version for system.info: 5 or 3.
  void Connected(int mqtt_version = 5);
  void ConnectionLost();
  bool connected() const {
    return connected_;
  }
  // The last status of the login is armed: an anonymous client at the outer port then reads only that status.
  bool login_armed() const {
    return login_armed_;
  }

  // A message from the broker; retained marks one the broker kept, not one sent live. A request with a response topic
  // is answered only there, with its correlation data; one with an invalid response topic is refused on rpc/response.
  void OnMqtt(const std::string& topic, std::string_view payload, bool retained, const ResponseRoute& route = {});

  void OnRobotState(const RobotStateView& state);
  // The reasons of the emergency (bits as in robot_state) changed at t: its log line. A REMOTE_STOP latched shortly
  // after a stop was answered at rest (a start was on its way) is one event as well.
  void OnReasonChange(uint32_t before, uint32_t after, double t);
  // The sensor under its own id; provider names the publisher it came from (OnProviders); empty: not known, the
  // sensor stays for good.
  void OnSensor(const SensorDescription& sensor, const std::string& provider = "");
  // id is the own id of the sensor.
  void OnSensorValue(const std::string& id, const Json& value, double stamp);
  // provider: the process that sent them; its actions go with it (OnProviders).
  void OnActions(const std::string& prefix, const std::vector<ActionItem>& items, const std::string& provider = "");
  void OnParams(std::string_view message);
  void OnPublish(const std::string& topic, const std::string& payload, bool retain);
  void OnMap(const std::string& text);
  // From hw/capabilities: the platform, stop_release, blade_height, board and standby of system.info.
  void OnPlatform(const std::string& platform, const Json& stop_release = Json(), const Json& blade_height = Json(),
                  const Json& board = Json(), bool standby = false);
  // logic/setting_notices, for system.info.
  void OnSettingNotices(std::string_view text);
  // provider as for OnSensor. Another provider under the name of a node is a new instance of it: the calls its old
  // one still owes an answer get -32601.
  // app: its methods only for the accounts of the app (MethodTable::SetNode).
  void OnRpcMethods(const std::string& node, const std::vector<std::string>& methods,
                    const std::string& provider = "", const std::vector<std::string>& app = {});
  // The publishers of methods and sensors the graph has now, checked once a second. One that is missing in
  // kProviderChecks checks in a row is gone: its methods leave rpc.methods, the calls it still owes an answer get
  // -32601, its sensors leave sensor_infos/json and sensors.list.
  void OnProviders(const std::set<std::string>& alive);
  // A few times a second: METHODS_CHANGED once rpc.methods or rpc.app_methods has been another list for
  // kMethodsCollectS, held back until the broker is connected. t is the time of the event.
  void Tick(double t);
  // Answers of the nodes for MQTT under the id the client sent, to where its request wanted them; calls one node makes
  // of another (ids beginning with kInternalCall) stay in ROS, an answer to a call no longer open or to an id the
  // bridge did not give is dropped.
  void OnRpcResponse(const std::string& id, std::string_view result);
  void OnRpcError(const std::string& id, int code, std::string_view message, std::string_view data);
  void OnLog(double t, int level, std::string_view node, std::string_view message);
  // What became of a stop of Outbox.stops, none without an answer of mowbite_safety: stopped and at rest are sent to
  // the client, a stop that latched first is one REMOTE_STOP; neither is only logged, the app tells to press STOP at
  // the mower when no answer comes.
  void OnStopAnswer(const std::string& client, const std::optional<StopAnswer>& answer, double t);
  // position/json, from the node's timer.
  void SendPosition(double x, double y, double heading, const PoseAttributes& attributes);
  // What came due of the live view (live.h).
  void SendLive(const std::string& topic, const std::string& payload);

  Outbox Take();

 private:
  // What a flood may repeat gets one line a minute at most, with the count since the last one: it would push the real
  // warnings out of logs.recent.
  struct RareLine {
    std::size_t count = 0;
    std::optional<double> told;
    // Counts one more; how many the line due now tells of, 0 while none is due.
    std::size_t Due(double now);
  };
  void SendRemoteStop(double t);
  // Where the answer to a request goes.
  struct Reply {
    std::string topic;
    std::optional<std::string> correlation;
    // Sent by the host on kConfirmedTopic: the full answer, nothing held back.
    bool confirmed = false;
    // The token of the response topic, empty without one.
    std::string client;
    // The account whose branch the request came on, empty for every other way.
    std::string account;
    bool remote = false;
  };
  // Where a request came from: neither for rpc/request.
  struct Origin {
    // Of the host on kConfirmedTopic.
    bool confirmed = false;
    // The account of the app's branch.
    std::string account;
    // The client of rpc/remote.
    std::string remote;
  };

  template <typename F>
  void Guard(const char* where, F&& f);
  void Request(std::string_view payload, const ResponseRoute& route, const Origin& from);
  void OnHostStatus(std::string_view payload);
  void OnAuthStatus(std::string_view payload);
  void OnHostEvent(std::string_view payload);
  // bridge/app_access when it is not what was sent last.
  void AppAccess();
  void OnHostRoute(std::string_view payload);
  void OnHostCellular(std::string_view payload);
  // A notify.* answer outside the box while a password is set: whether a topic and how many phones, not which.
  static Json Withheld(Json answer);
  void Answer(const RpcCall& call, const Reply& to);
  // Takes the mark out of the params of a command that may carry one (mowbite_api::TakesMark): false once it is
  // answered with a refusal, else with latch_count of its robot_state, unset without a mark.
  bool MarkHolds(const RpcCall& call, const Reply& to, Json* params, std::optional<uint32_t>* latch_count);
  // -32600 with data {event REQUEST_REFUSED, reason, ...}.
  std::string RefuseRequest(const Json& id, const std::string& reason, const std::string& message, Json fields = {});
  void Send(const std::string& topic, const std::string& payload, bool retain);
  void SendReply(const Reply& to, const std::string& payload);
  // A result reply, or kInternalError for one larger than kMaxReplyBytes.
  void SendResult(const Reply& to, const Json& id, const std::string& payload);
  void Keep(const std::string& topic, const std::string& payload);
  void Event(const Json& event);
  void Log(int level, std::string text);
  double Now() const;
  // The id for the node of a call with this id of the client.
  std::string Open(const Json& id, const std::string& method, const Reply& to);
  // The client's id of the call with this id for the node, where its answer goes and its method; false when it is
  // not open.
  bool Close(const std::string& node_id, Json* id, Reply* to, std::string* method = nullptr);
  // rpc.methods and rpc.app_methods in one sorted list, as METHODS_CHANGED tells them.
  std::vector<std::string> Offered() const;
  // Starts the time to collect when Offered is not the list told last.
  void NoteMethods();
  // -32601 to every open call of one of these methods.
  void FailCalls(const std::set<std::string>& methods);
  // Calls open longer than kCallWaitS end with kInternalError.
  void ExpireCalls(double now);

  BridgeConfig config_;
  bool connected_ = false;
  // The accounts of the app taken back since the start, oldest first, and the last bridge/app_access sent.
  std::vector<std::string> revoked_;
  std::string app_access_sent_;
  // From kAuthStatusTopic: the login is armed, a password is set, and the calls that then go only in the box.
  bool login_armed_ = false;
  bool login_set_ = false;
  std::set<std::string> confirm_;
  // The host writes the rights of the app's branches (app_rpc of the status): only then are app methods offered.
  bool app_rpc_ = false;
  int mqtt_version_ = 5;
  std::string platform_;
  Json stop_release_;
  Json blade_height_;
  Json board_;
  bool standby_ = false;
  // From the last mowbite/host/status of an online host; an offline host leaves it as it was.
  // The last host_updated sent.
  std::optional<bool> host_updated_;
  Json setup_wifi_gesture_;
  Json setting_notices_ = Json::array();
  int map_frame_open_ = 0;
  // current_state and current_sub_state of the last robot_state, for refused requests.
  std::string state_;
  std::string sub_state_;
  Marks marks_;
  MethodTable methods_;
  // Offered() as METHODS_CHANGED told it last; the bridge's own methods count as told.
  std::vector<std::string> told_methods_;
  // Since when rpc.methods is another list, by the clock of the open calls.
  std::optional<double> methods_changed_;
  // The provider of each node with methods, of each list of actions and of each sensor, and the checks in a row a
  // provider was missing in.
  std::map<std::string, std::string> node_provider_;
  std::map<std::string, std::string> action_provider_;
  // Actions with a NUL byte dropped, commands refused for their mark.
  RareLine nul_actions_;
  RareLine late_commands_;
  // Stops given out and not answered yet; those dropped beyond kMaxOpenStops.
  std::size_t open_stops_ = 0;
  RareLine dropped_stops_;
  // When a stop was answered at rest, until its latch came or another stop latched.
  std::optional<double> at_rest_told_;
  // The REMOTE_STOP latched now was told before the answer of its stop.
  bool latch_told_ = false;
  std::map<std::string, std::string> sensor_provider_;
  std::map<std::string, int> missed_;
  std::map<std::string, LocalMethod> local_;
  bool asked_from_away_ = false;
  EventSink sink_;
  ParamTable params_;
  WarnLog warnings_;
  std::map<std::string, SensorDescription> sensors_;
  std::map<std::string, SensorReading> readings_;
  std::map<std::string, std::vector<ActionItem>> actions_;
  // Retained texts in the order they first came, sent again after each connect.
  std::vector<std::string> kept_order_;
  std::map<std::string, std::string> kept_;
  // Retained texts cleared while not connected, cleared at the broker at the next connect.
  std::set<std::string> cleared_;
  std::optional<std::string> booted_;
  // The calls at the nodes by their number: the client's id, the method, since when and where the answer goes; the
  // node gets tag_ + number.
  struct OpenCall {
    Json id;
    std::string method;
    double since = 0;
    Reply to;
  };
  std::map<uint64_t, OpenCall> open_;
  // Answers the open call with this error and removes it; the call after it.
  std::map<uint64_t, OpenCall>::iterator EndCall(std::map<uint64_t, OpenCall>::iterator call, int code,
                                                 const std::string& message);
  std::string tag_;
  uint64_t next_call_ = 0;
  // Each problem of an event against the catalog is logged once.
  std::set<std::string> event_problems_;
  Outbox out_;
};

// The WARN line for <data_dir>/container_exit.json, written by the launch before it starts the container again.
std::string RestartWarning(std::string_view note);

// The WARN line for <data_dir>/data_rollback.json: the launch took the data back to an older schema for an older image,
// the changes since the update wait in a backup.
std::string RollbackWarning(std::string_view note);

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_BRIDGE_CORE_H

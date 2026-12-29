#include <algorithm>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/mqtt_publish.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/rpc_error.hpp>
#include <mowbite_msgs/msg/rpc_methods.hpp>
#include <mowbite_msgs/msg/rpc_request.hpp>
#include <mowbite_msgs/msg/rpc_response.hpp>
#include <mowbite_msgs/msg/sound_play.hpp>
#include <mowbite_msgs/msg/sound_state.hpp>
#include <mowbite_msgs/msg/sound_tone.hpp>
#include <mowbite_msgs/srv/sound_file.hpp>
#include <mowbite_msgs/srv/talk_seat.hpp>
#include <optional>
#include <sys/wait.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int64.hpp>
#include <string>
#include <vector>

#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/json_rpc.h"
#include "mowbite_bridge/rpc_reply.h"
#include "mowbite_hold/file_io.h"
#include "mowbite_journal/journal.h"
#include "mowbite_sound/board_sink.h"
#include "mowbite_sound/convert.h"
#include "mowbite_sound/player.h"
#include "mowbite_sound/sound_service.h"
#include "mowbite_sound/talk.h"
#include "mowbite_time/quiet_source.h"
#include "mowbite_watch/attach.h"

namespace mowbite_sound {

namespace {

// Longest run of the converter for one file in s.
constexpr double kConvertTimeout = 30.0;
// How often the executor looks whether the import or the check of an upload is done, in s.
constexpr double kImportPoll = 0.5;
constexpr double kUploadPoll = 0.1;
// How often the files of the board are compared with the sounds, in s.
constexpr double kBoardPoll = 0.5;
// Largest file for the board in bytes; 30 s at 32 kbit/s are 120 KB.
constexpr size_t kMaxBoardBytes = 512 << 10;
// s until an import that found no sound card is tried again.
constexpr double kImportRetry = 30.0;
constexpr int kLogEveryMs = 10000;
// How often the talk looks at its deadlines, in s.
constexpr double kTalkPoll = 0.1;

rclcpp::QoS LatchedQos(size_t depth) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
}

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double WallSeconds() {
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

// The parameters of the node; output is none when they are not valid.
struct NodeConfig {
  SoundConfig sound;
  std::string output;
  std::string device;
  std::string file;
  std::string converter;
  // The program that makes the MP3 a board plays from a WAV (output hw).
  std::string encoder;
  std::vector<std::string> vendor_dirs;
  // Situation -> the vendor's code of its announcement.
  std::map<std::string, std::string> vendor_codes;
  // The most gain of a talk of the app, 0 for none; mowbite_talk, which reads it from the stream server.
  double talk_max_gain = 0;
  std::string talk_program;
};

// A file encoded for the board, or why not.
struct Encoded {
  std::string name;
  std::optional<std::string> bytes;
  std::string error;
};

// What the import found, or why sound.* stays off.
struct Imported {
  std::map<std::string, SoundFile> files;
  std::vector<std::string> notes;
  std::string error;
};

}  // namespace

// The sounds: announcements for the events and states of the mower, the emergency over all of them (G33: a sound ends
// within 0.1 s of hw/status telling it, then only EMERGENCY or LIFT_TRIGGERED), and sound.* through the bridge. The
// vendor's MP3 are converted by mowbite_sound_convert, a process of its own, once at the start, an upload after its
// last part in a thread of its own. With output none it offers no method and plays nothing. The alarms play from the
// start, without a file as the tone of the player; sound.* comes once the card answered and a file is there. The quiet
// time with the time zone of schedule/tz, time/clock and gps/datum. With output hw the speaker is the one of a board
// behind hw/sound: sound.* comes once the board offers its sound, also without a file; the owner says whether a
// speaker is connected (hw/sound/firmware_sounds tells the driver whether the firmware is to keep quiet or have its
// sounds back), and from then on the files of the board follow the sounds, each encoded by the program encoder in a
// thread of its own.
class SoundNode : public rclcpp::Node {
 public:
  explicit SoundNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("mowbite_sound", mowbite_component::StartupOnly(options)),
        config_(LoadConfig()),
        sink_(MakeSink()),
        service_(config_.sound, sink_.get()) {
    watch_ = mowbite_watch::Attach(*this);
    if (!sink_) {
      RCLCPP_INFO(get_logger(), "output none: no sound.* methods, no sound");
      return;
    }
    std::error_code error;
    std::filesystem::create_directories(config_.sound.dir, error);
    const std::string problem = service_.Load();
    if (!problem.empty()) RCLCPP_ERROR(get_logger(), "%s; the vendor's sounds are taken again", problem.c_str());
    const std::string os_problem = service_.MakeOsSounds();
    if (!os_problem.empty()) RCLCPP_ERROR(get_logger(), "Sounds of the OS not written: %s", os_problem.c_str());
    board_ = dynamic_cast<BoardSink*>(sink_.get());
    if (board_) ListenToBoard();

    // The alarms do not wait for the card or the import: without a file they play the tone of the player.
    Listen();
    imported_ = std::async(std::launch::async, [this, have = service_.files()] { return Import(have); });
    import_timer_ = create_wall_timer(std::chrono::duration<double>(kImportPoll), [this] { OnImportPoll(); });
  }

  // The import and the check of an upload end after the file they convert; their futures wait for them.
  ~SoundNode() override {
    stopping_ = true;
    // The player tells the end of a talk from its thread, so it goes before the talk.
    if (talk_) sink_.reset();
  }

 private:
  NodeConfig LoadConfig() {
    NodeConfig config;
    SoundConfig& sound = config.sound;
    config.output = declare_parameter("output", std::string("none"));
    config.device = declare_parameter("device", std::string());
    config.file = declare_parameter("file", std::string());
    config.converter = declare_parameter("converter", std::string());
    config.encoder = declare_parameter("encoder", std::string("/usr/bin/lame"));
    sound.max_volume = declare_parameter("max_volume", sound.max_volume);
    config.talk_max_gain = declare_parameter("talk_max_gain", 0.0);
    config.talk_program = declare_parameter("talk_program", std::string());
    const int64_t volume = declare_parameter("volume", static_cast<int64_t>(sound.volume));
    sound.min_gap = declare_parameter("min_gap", sound.min_gap);
    sound.os_sounds = declare_parameter("os_sounds", sound.os_sounds);
    config.vendor_dirs = declare_parameter("vendor_dirs", std::vector<std::string>{});
    const auto codes = declare_parameter("vendor_codes", std::vector<std::string>{});
    const std::string data_dir = declare_parameter("data_dir", std::string());
    sound.dir = data_dir + "/sounds";
    const double reserve_mb = declare_parameter("journal_reserve_mb", mowbite_journal::Options().reserve_mb);
    sound.reserve_bytes = static_cast<int64_t>(std::max(0.0, reserve_mb) * 1e6);
    try {
      const std::string lib = ament_index_cpp::get_package_prefix("mowbite_sound") + "/lib/mowbite_sound/";
      if (config.converter.empty()) config.converter = lib + "mowbite_sound_convert";
      if (config.talk_program.empty()) config.talk_program = lib + "mowbite_talk";
    } catch (const std::exception&) {
    }

    std::string why;
    for (const auto& entry : codes) {
      // A platform without announcements of a vendor names one empty entry.
      if (entry.empty()) continue;
      const size_t equals = entry.find('=');
      const std::string situation = entry.substr(0, equals);
      if (equals == std::string::npos || !IsSituation(situation) || equals + 1 == entry.size()) {
        why = "vendor_codes are SITUATION=code with a situation of sound.list, not " + entry;
        break;
      }
      config.vendor_codes[situation] = entry.substr(equals + 1);
    }
    if (config.output != "none" && config.output != "alsa" && config.output != "file" && config.output != "hw") {
      why = "output is none, alsa, file or hw";
    } else if (config.output == "file" && config.file.empty()) {
      why = "output file needs file";
    } else if (config.output != "none" && data_dir.empty()) {
      why = "the sounds need data_dir";
    } else if (!(sound.max_volume >= 0 && sound.max_volume <= 1) || volume < 0 || volume > 100 ||
               !(sound.min_gap >= 0)) {
      why = "max_volume is 0 to 1, volume 0 to 100, min_gap at least 0";
    } else if (!(config.talk_max_gain >= 0 && config.talk_max_gain <= 1)) {
      why = "talk_max_gain is 0 to 1";
    }
    if (!why.empty()) {
      RCLCPP_ERROR(get_logger(), "Invalid parameters (%s): no sound", why.c_str());
      config.output = "none";
    }
    sound.volume = static_cast<int>(std::clamp<int64_t>(volume, 0, 100));
    // Whether a speaker is connected to the board only its owner knows.
    sound.ask_speaker = config.output == "hw";
    return config;
  }

  std::unique_ptr<Sink> MakeSink() {
    if (config_.output == "none") return nullptr;
    if (config_.output == "hw") return std::make_unique<BoardSink>(BoardWays());
    auto output = config_.output == "alsa" ? MakeAlsaOutput(config_.device) : MakeFileOutput(config_.file);
    return std::make_unique<Player>(std::move(output), [this](const std::string& problem) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, kLogEveryMs, "%s", problem.c_str());
    });
  }

  // In a thread of its own: the card, then the vendor's announcements that are not converted yet.
  Imported Import(const std::map<std::string, SoundFile>& have) {
    Imported out;
    if (config_.output == "alsa" && !ProbeAlsa(config_.device, &out.error)) return out;
    out.files = ImportVendor(config_.sound.dir, have, config_.vendor_codes, VendorDirs(config_.vendor_dirs),
                             Converter(), &out.notes);
    return out;
  }

  Convert Converter() {
    return [this](const std::string& mp3, const std::string& wav, std::string* error) {
      if (stopping_) {
        *error = "the node stops";
        return Converted::kFailed;
      }
      int code = -1;
      if (RunProgram({config_.converter, mp3, wav}, kConvertTimeout, error, &code)) return Converted::kOk;
      if (code == kExitNotMp3) return Converted::kNotMp3;
      if (code == kExitTooLong) return Converted::kTooLong;
      return Converted::kFailed;
    };
  }

  void OnImportPoll() {
    if (!imported_.valid()) {
      if (MonotonicSeconds() < retry_at_) return;
      imported_ = std::async(std::launch::async, [this, have = service_.files()] { return Import(have); });
      return;
    }
    if (imported_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    Imported imported = imported_.get();
    if (!imported.error.empty()) {
      // A card that is busy or not there yet at boot: tried again, the alarms go on meanwhile.
      RCLCPP_ERROR(get_logger(), "%s: no sound.* methods yet, trying again in %.0f s", imported.error.c_str(),
                   kImportRetry);
      retry_at_ = MonotonicSeconds() + kImportRetry;
      return;
    }
    import_timer_->cancel();
    for (const auto& note : imported.notes) RCLCPP_WARN(get_logger(), "%s", note.c_str());
    const std::string problem = service_.SetFiles(std::move(imported.files));
    if (!problem.empty()) RCLCPP_ERROR(get_logger(), "Cannot keep sounds.json: %s", problem.c_str());
    // A board starts without a sound: its first ones are uploads.
    if (!board_ && service_.files().empty() && service_.uploads().empty()) {
      RCLCPP_ERROR(get_logger(), "No sound file: no sound.* methods, no sound");
      return;
    }
    RCLCPP_INFO(get_logger(), "%zu sounds and %zu uploads at volume %d", service_.files().size(),
                service_.uploads().size(), service_.volume());
    imported_done_ = true;
    StartOnce();
  }

  // sound.* once the import is done and, with a board, once it offered its sound.
  void StartOnce() {
    if (started_ || !imported_done_ || (board_ && !board_seen_)) return;
    started_ = true;
    Start();
  }

  // hw/sound of the driver as the sink uses it.
  BoardPort BoardWays() {
    BoardPort port;
    port.play = [this](const std::string& name, int volume, bool preempt) {
      mowbite_msgs::msg::SoundPlay msg;
      msg.name = name;
      msg.volume = static_cast<uint8_t>(volume);
      msg.preempt = preempt;
      play_pub_->publish(msg);
    };
    port.tone = [this](const std::vector<BoardNote>& notes, int volume, bool preempt) {
      mowbite_msgs::msg::SoundTone msg;
      for (const auto& note : notes) {
        msg.hz.push_back(note.hz);
        msg.ms.push_back(note.ms);
      }
      msg.volume = static_cast<uint8_t>(volume);
      msg.preempt = preempt;
      tone_pub_->publish(msg);
    };
    port.stop = [this] { stop_pub_->publish(std_msgs::msg::Empty()); };
    port.encode = [this](const std::string& name, const std::string& wav) {
      encoding_ = std::async(std::launch::async, [this, name, wav] { return Encode(name, wav); });
    };
    port.put = [this](const std::string& name, const std::string& bytes) { SendFile(*put_client_, name, bytes); };
    port.remove = [this](const std::string& name) { SendFile(*remove_client_, name, ""); };
    port.log = [this](const std::string& line) { RCLCPP_INFO(get_logger(), "%s", line.c_str()); };
    return port;
  }

  void ListenToBoard() {
    play_pub_ = create_publisher<mowbite_msgs::msg::SoundPlay>("hw/sound/play", 4);
    tone_pub_ = create_publisher<mowbite_msgs::msg::SoundTone>("hw/sound/tone", 4);
    stop_pub_ = create_publisher<std_msgs::msg::Empty>("hw/sound/stop", 1);
    firmware_sounds_pub_ = create_publisher<std_msgs::msg::String>("hw/sound/firmware_sounds", LatchedQos(1));
    put_client_ = create_client<mowbite_msgs::srv::SoundFile>("hw/sound/put");
    remove_client_ = create_client<mowbite_msgs::srv::SoundFile>("hw/sound/remove");
    board_state_sub_ = create_subscription<mowbite_msgs::msg::SoundState>(
        "hw/sound/state", LatchedQos(1), [this](mowbite_msgs::msg::SoundState::ConstSharedPtr msg) {
          board_->OnState({msg->available, msg->listed, msg->files, msg->transfer, msg->last_name, msg->last_code},
                          MonotonicSeconds());
          const std::string error = service_.OnFirmwareSounds(msg->firmware_sounds);
          if (!error.empty()) RCLCPP_WARN(get_logger(), "What the board took is not stored: %s", error.c_str());
          if (!msg->available) return;
          board_seen_ = true;
          StartOnce();
        });
    board_timer_ = create_wall_timer(std::chrono::duration<double>(kBoardPoll), [this] { OnBoardPoll(); });
    OnBoardPoll();
  }

  // The word of the owner to the driver, the files the board should hold, and the next step towards them.
  void OnBoardPoll() {
    if (encoding_.valid() && encoding_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      Encoded encoded = encoding_.get();
      board_->OnEncoded(encoded.name, std::move(encoded.bytes), encoded.error);
    }
    const std::string firmware_sounds = service_.FirmwareSoundsWanted();
    if (firmware_sounds_sent_ != firmware_sounds) {
      std_msgs::msg::String msg;
      msg.data = firmware_sounds;
      firmware_sounds_pub_->publish(msg);
      firmware_sounds_sent_ = firmware_sounds;
    }
    std::map<std::string, std::string> wanted;
    for (const auto& [sha256, wav] : service_.ActiveWavs()) wanted[BoardName(sha256)] = wav;
    board_->SetWanted(std::move(wanted), service_.HostSounds());
    board_->Tick(MonotonicSeconds());
  }

  // In a thread of its own: the WAV as the MP3 with 16 kHz and one channel that the board plays.
  Encoded Encode(const std::string& name, const std::string& wav) {
    Encoded out{name, std::nullopt, ""};
    if (stopping_) {
      out.error = "the node stops";
      return out;
    }
    const std::string path = config_.sound.dir + "/" + name + ".new";
    std::string bytes;
    if (RunProgram({config_.encoder, "--quiet", "-m", "m", "--resample", "16", "--cbr", "-b", "32", wav, path},
                   kConvertTimeout, &out.error) &&
        mowbite_hold::ReadSmallFile(path, kMaxBoardBytes, &bytes, &out.error) == mowbite_hold::FileRead::kText) {
      out.bytes = std::move(bytes);
    } else if (out.error.empty()) {
      out.error = "the encoded file is larger than " + std::to_string(kMaxBoardBytes) + " bytes";
    }
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
    return out;
  }

  // hw/sound/put or remove; the answer goes to the sink, UNAVAILABLE without the driver.
  void SendFile(rclcpp::Client<mowbite_msgs::srv::SoundFile>& client, const std::string& name,
                const std::string& bytes) {
    client.prune_pending_requests();
    if (!client.service_is_ready()) {
      board_->OnAnswer(name, "UNAVAILABLE", MonotonicSeconds());
      return;
    }
    auto request = std::make_shared<mowbite_msgs::srv::SoundFile::Request>();
    request->name = name;
    request->data.assign(bytes.begin(), bytes.end());
    client.async_send_request(request, [this, name](rclcpp::Client<mowbite_msgs::srv::SoundFile>::SharedFuture answer) {
      board_->OnAnswer(name, answer.get()->code, MonotonicSeconds());
    });
  }

  // The emergency, the state, the events and the hold, from the start of the node.
  void Listen() {
    status_sub_ = create_subscription<mowbite_msgs::msg::HardwareStatus>(
        "hw/status", 10, [this](mowbite_msgs::msg::HardwareStatus::ConstSharedPtr msg) {
          service_.OnDriverEmergency(msg->emergency, msg->emergency_reason, MonotonicSeconds());
        });
    state_sub_ = create_subscription<mowbite_msgs::msg::RobotState>(
        "bridge/robot_state", 10, [this](mowbite_msgs::msg::RobotState::ConstSharedPtr msg) {
          service_.OnRobotState(msg->current_state, msg->emergency, msg->emergency_reason, msg->is_charging,
                                msg->battery_percentage, MonotonicSeconds(), msg->current_sub_state);
        });
    publish_sub_ = create_subscription<mowbite_msgs::msg::MqttPublish>(
        "bridge/publish", 100, [this](mowbite_msgs::msg::MqttPublish::ConstSharedPtr msg) {
          if (msg->topic != "events/json") return;
          service_.OnEvent(Json::parse(msg->payload, nullptr, false), MonotonicSeconds());
        });
    alarm_sub_ = create_subscription<std_msgs::msg::String>(
        "logic/alarm", LatchedQos(1), [this](std_msgs::msg::String::ConstSharedPtr msg) {
          service_.OnAlarm(Json::parse(msg->data, nullptr, false), MonotonicSeconds());
        });
    hold_sub_ = create_subscription<std_msgs::msg::Int64>(
        "logic/hold", LatchedQos(1), [this](std_msgs::msg::Int64::ConstSharedPtr msg) { service_.SetHold(msg->data); });
    quiet_source_ = std::make_unique<mowbite_time::QuietSource>(
        *this, [this](const mowbite_time::QuietFacts& facts, int64_t wall) { service_.SetQuietFacts(facts, wall); });
    // For mowbite_logic: docking starts again by itself only while its tone plays; again each second.
    docking_tone_pub_ = create_publisher<std_msgs::msg::Bool>("sound/docking_tone", LatchedQos(1));
    docking_tone_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      std_msgs::msg::Bool msg;
      msg.data = service_.DockingTonePlays();
      docking_tone_pub_->publish(msg);
    });
  }

  // sound.* through the bridge, once the files are there.
  void Start() {
    methods_pub_ = create_publisher<mowbite_msgs::msg::RpcMethods>("bridge/rpc/methods", LatchedQos(50));
    response_pub_ = create_publisher<mowbite_msgs::msg::RpcResponse>("bridge/rpc/response", 100);
    error_pub_ = create_publisher<mowbite_msgs::msg::RpcError>("bridge/rpc/error", 100);
    request_sub_ = create_subscription<mowbite_msgs::msg::RpcRequest>(
        "bridge/rpc/request", 100, [this](mowbite_msgs::msg::RpcRequest::ConstSharedPtr msg) { OnRequest(*msg); });

    PublishMethods();
    player_ = dynamic_cast<Player*>(sink_.get());
    if (player_ && config_.talk_max_gain > 0) OfferTalk();
  }

  // sound.* and, while camera/talk_seat is there, talk.* for the app.
  void PublishMethods() {
    mowbite_msgs::msg::RpcMethods methods;
    methods.node_id = "mowbite_sound";
    methods.methods = service_.Offered();
    if (talk_offered_) methods.app_methods = TalkControl::Methods();
    methods_pub_->publish(methods);
  }

  // talk.* through the player: the place from mowbite_camera, the access from the bridge.
  void OfferTalk() {
    publish_pub_ = create_publisher<mowbite_msgs::msg::MqttPublish>("bridge/publish", 100);
    seat_client_ = create_client<mowbite_msgs::srv::TalkSeat>("camera/talk_seat");
    talk_ = std::make_unique<TalkControl>(service_, config_.talk_max_gain, TalkWays());
    camera_talk_sub_ = create_subscription<std_msgs::msg::String>(
        "camera/talk", 10, [this](std_msgs::msg::String::ConstSharedPtr msg) {
          const Json news = Json::parse(msg->data, nullptr, false);
          if (!news.is_object() || !news.value("number", Json()).is_number_unsigned() ||
              !news.value("state", Json()).is_string()) {
            return;
          }
          talk_->OnCameraTalk(news["number"].get<uint64_t>(), news["state"].get<std::string>(), MonotonicSeconds());
        });
    access_sub_ = create_subscription<std_msgs::msg::String>(
        "bridge/app_access", LatchedQos(1), [this](std_msgs::msg::String::ConstSharedPtr msg) {
          talk_->OnAccess(ParseAppAccess(msg->data), MonotonicSeconds());
        });
    talk_timer_ = create_wall_timer(std::chrono::duration<double>(kTalkPoll), [this] { OnTalkPoll(); });
    RCLCPP_INFO(get_logger(), "talk.* once camera/talk_seat is there, at most gain %.2f", config_.talk_max_gain);
  }

  TalkPort TalkWays() {
    TalkPort port;
    port.seat = [this](bool open, bool tls) {
      if (!seat_client_->service_is_ready()) return false;
      SendSeat(open, tls);
      return true;
    };
    port.begin = [this](const std::string& source, const std::string& key, double gain, double max_s, uint64_t id,
                        std::string* error) {
      auto program = std::make_unique<TalkProgram>();
      int out = -1;
      if (!program->Start(config_.talk_program, source, key, &out, error)) return false;
      LiveTalk live;
      live.input = MakeFdInput(out);
      live.gain = gain;
      live.max_s = max_s;
      live.ended = [this, id](TalkEnd why) { talk_->OnPlayerEnded(id, why); };
      player_->Talk(std::move(live));
      program_ = std::move(program);
      return true;
    };
    port.end = [this] {
      player_->EndTalk();
      if (!program_) return;
      program_->Stop();
      // Reaped by its own thread; dropped once it ended, so that nothing here waits for it.
      stopped_programs_.push_back(std::move(program_));
    };
    port.exited_well = [this]() -> std::optional<bool> {
      if (!program_ || !program_->Ended()) return std::nullopt;
      const int status = *program_->Ended();
      return WIFEXITED(status) && WEXITSTATUS(status) == 0;
    };
    port.answer = [this](const std::string& id, const RpcOutcome& outcome) { Answer("talk.*", id, outcome); };
    port.event = [this](const std::string& type, const Json& details) {
      mowbite_msgs::msg::MqttPublish msg;
      msg.topic = "events/json";
      msg.payload = mowbite_bridge::BuildEvent(type, details, WallSeconds()).dump();
      publish_pub_->publish(msg);
    };
    port.status = [this](const Json& status) {
      mowbite_msgs::msg::MqttPublish msg;
      msg.topic = kTalkStatusTopic;
      msg.payload = status.is_null() ? "" : status.dump();
      msg.retain = true;
      publish_pub_->publish(msg);
    };
    port.log = [this](const std::string& line) { RCLCPP_INFO(get_logger(), "%s", line.c_str()); };
    return port;
  }

  // camera/talk_seat; only the answer for a new place goes to the talk.
  void SendSeat(bool open, bool tls = false) {
    seat_client_->prune_pending_requests();
    auto request = std::make_shared<mowbite_msgs::srv::TalkSeat::Request>();
    request->open = open;
    request->tls = tls;
    if (!open) {
      seat_client_->async_send_request(request);
      return;
    }
    seat_client_->async_send_request(request, [this](rclcpp::Client<mowbite_msgs::srv::TalkSeat>::SharedFuture f) {
      const auto& answer = *f.get();
      talk_->OnSeat({answer.refused, answer.message, answer.url, answer.expires, answer.source, answer.key,
                     answer.number},
                    MonotonicSeconds(), WallSeconds());
    });
  }

  void OnTalkPoll() {
    const double now = MonotonicSeconds();
    talk_->Tick(now);
    stopped_programs_.erase(std::remove_if(stopped_programs_.begin(), stopped_programs_.end(),
                                           [](const auto& program) { return program->Ended().has_value(); }),
                            stopped_programs_.end());
    const bool ready = seat_client_->service_is_ready();
    // A place left over from before a restart of this node ends once the service is there.
    if (ready && !seat_seen_) {
      seat_seen_ = true;
      if (!talk_->Busy()) SendSeat(false);
    }
    if (ready != talk_offered_) {
      talk_offered_ = ready;
      RCLCPP_INFO(get_logger(), ready ? "talk.* offered" : "talk.* no longer offered: camera/talk_seat is gone");
      PublishMethods();
    }
  }

  void OnRequest(const mowbite_msgs::msg::RpcRequest& request) {
    if (talk_ && talk_->Call(request.method, request.id, request.account, request.params, MonotonicSeconds())) return;
    // A method of another node, which answers it; its params (a map, say) are not parsed here.
    const auto& methods = service_.Offered();
    if (std::find(methods.begin(), methods.end(), request.method) == methods.end()) return;
    Json params = Json::object();
    if (!request.params.empty()) params = Json::parse(request.params, nullptr, false);
    const std::optional<RpcOutcome> outcome =
        params.is_discarded() ? mowbite_bridge::InvalidParams("The parameters are not valid JSON")
                              : service_.Call(request.method, params, MonotonicSeconds());
    if (!outcome) return;
    if (std::optional<UploadJob> job = service_.TakeUploadJob()) {
      upload_id_ = request.id;
      checked_ = std::async(std::launch::async, [job = std::move(*job), convert = Converter()] {
        return FinishUpload(job, convert);
      });
      upload_timer_ = create_wall_timer(std::chrono::duration<double>(kUploadPoll), [this] { OnUploadPoll(); });
      return;
    }
    Answer(request.method, request.id, *outcome);
  }

  void OnUploadPoll() {
    if (checked_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    upload_timer_->cancel();
    const RpcOutcome outcome = service_.CompleteUpload(checked_.get());
    if (outcome.ok) RCLCPP_INFO(get_logger(), "Upload kept: %s", outcome.result.dump().c_str());
    Answer("sound.upload", upload_id_, outcome);
  }

  void Answer(const std::string& method, const std::string& id, const RpcOutcome& outcome) {
    if (!outcome.ok) RCLCPP_WARN(get_logger(), "%s refused: %s", method.c_str(), outcome.message.c_str());
    mowbite_bridge::PublishOutcome(id, outcome, *response_pub_, *error_pub_);
  }

  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  NodeConfig config_;
  std::unique_ptr<Sink> sink_;
  SoundService service_;
  // sink_ when the speaker is the one of a board (output hw).
  BoardSink* board_ = nullptr;
  bool board_seen_ = false;
  bool imported_done_ = false;
  bool started_ = false;
  std::optional<std::string> firmware_sounds_sent_;
  std::future<Encoded> encoding_;
  std::atomic<bool> stopping_{false};
  std::future<Imported> imported_;
  // When an import that found no card is tried again (monotonic s).
  double retry_at_ = 0;
  // The check of the upload whose last part waits for its answer.
  std::future<UploadResult> checked_;
  std::string upload_id_;
  // The talk of the app: only with a player and talk_max_gain.
  Player* player_ = nullptr;
  std::unique_ptr<TalkControl> talk_;
  bool talk_offered_ = false;
  bool seat_seen_ = false;
  // mowbite_talk of the talk that goes on, and those stopped until they ended.
  std::unique_ptr<TalkProgram> program_;
  std::vector<std::unique_ptr<TalkProgram>> stopped_programs_;

  rclcpp::TimerBase::SharedPtr import_timer_;
  rclcpp::TimerBase::SharedPtr upload_timer_;
  rclcpp::TimerBase::SharedPtr board_timer_;
  rclcpp::TimerBase::SharedPtr docking_tone_timer_;
  rclcpp::TimerBase::SharedPtr talk_timer_;
  rclcpp::Publisher<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_pub_;
  rclcpp::Client<mowbite_msgs::srv::TalkSeat>::SharedPtr seat_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr camera_talk_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr access_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr docking_tone_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SoundPlay>::SharedPtr play_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SoundTone>::SharedPtr tone_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr firmware_sounds_pub_;
  rclcpp::Client<mowbite_msgs::srv::SoundFile>::SharedPtr put_client_;
  rclcpp::Client<mowbite_msgs::srv::SoundFile>::SharedPtr remove_client_;
  rclcpp::Subscription<mowbite_msgs::msg::SoundState>::SharedPtr board_state_sub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcMethods>::SharedPtr methods_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcResponse>::SharedPtr response_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcError>::SharedPtr error_pub_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcRequest>::SharedPtr request_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotState>::SharedPtr state_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr alarm_sub_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr hold_sub_;
  std::unique_ptr<mowbite_time::QuietSource> quiet_source_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_sound

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_sound::SoundNode)

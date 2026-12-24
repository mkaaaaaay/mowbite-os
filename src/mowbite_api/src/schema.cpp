#include <algorithm>
#include <map>
#include <set>

#include "internal.h"
#include "mowbite_api/catalog.h"
#include "mowbite_api/planner_schema.h"
#include "mowbite_api/setup.h"

namespace mowbite_api {

Json Texts(const UserTexts& texts) {
  Json out = Json::object();
  for (const auto& [language, text] : texts) {
    out[language] = {{"name", text.name}, {"help", text.help}, {"fix", text.fix}};
  }
  return out;
}

namespace {

const char* TypeName(Type type) {
  switch (type) {
    case Type::kString: return "string";
    case Type::kNumber: return "number";
    case Type::kInteger: return "integer";
    case Type::kBoolean: return "boolean";
    case Type::kObject: return "object";
    case Type::kArray: return "array";
    case Type::kAny: return "any";
  }
  return "string";
}


Json Property(const Field& field) {
  if (!field.defined.empty()) return {{"$ref", "#/$defs/" + field.defined}, {"description", field.text}};
  Json property = Json::object();
  if (field.type == Type::kAny) {
    // Any value, null included.
  } else if (field.nullable) {
    property["type"] = Json::array({TypeName(field.type), "null"});
  } else {
    property["type"] = TypeName(field.type);
  }
  if (!field.values.empty()) {
    property["enum"] = field.values;
    if (field.nullable) property["enum"].push_back(nullptr);
  }
  if (!field.value_texts.empty()) {
    Json texts = Json::object();
    for (const auto& [value, by_language] : field.value_texts) texts[value] = Texts(by_language);
    property["x-texts"] = std::move(texts);
  }
  if (!field.pattern.empty()) property["pattern"] = field.pattern;
  if (field.min) property["minimum"] = *field.min;
  // Of an array: how many items at most.
  if (field.max) property[field.type == Type::kArray ? "maxItems" : "maximum"] = *field.max;
  property["description"] = field.text;
  if (!field.unit.empty()) property["x-unit"] = field.unit;
  if (field.type == Type::kArray && (!field.fields.empty() || field.items)) {
    Field item = field;
    item.type = field.fields.empty() && field.items ? *field.items : Type::kObject;
    item.items.reset();
    item.nullable = false;
    item.values.clear();
    item.pattern.clear();
    item.unit.clear();
    item.max.reset();
    item.text = "One item";
    property["items"] = Property(item);
    return property;
  }
  if (!field.fields.empty()) {
    Json properties = Json::object();
    Json required = Json::array();
    for (const auto& inner : field.fields) {
      properties[inner.name] = Property(inner);
      if (inner.required) required.push_back(inner.name);
    }
    property["properties"] = properties;
    property["required"] = required;
    if (!field.open) property["additionalProperties"] = false;
  }
  return property;
}

// An object of these fields; a name that comes twice keeps its first entry.
Json Object(const std::string& text, const std::vector<const Field*>& fields, bool closed) {
  Json properties = Json::object();
  Json required = Json::array();
  std::map<std::string, std::string> units;
  for (const Field* field : fields) {
    if (properties.contains(field->name)) {
      // limit of two reasons in two units: the unit is in x-reasons then.
      if (units[field->name] != field->unit) properties[field->name].erase("x-unit");
      continue;
    }
    properties[field->name] = Property(*field);
    units[field->name] = field->unit;
    if (field->required) required.push_back(field->name);
  }
  Json object = {{"type", "object"}, {"description", text}, {"properties", properties}, {"required", required}};
  if (closed) object["additionalProperties"] = false;
  return object;
}

std::vector<const Field*> Pointers(const std::vector<Field>& fields) {
  std::vector<const Field*> out;
  out.reserve(fields.size());
  for (const auto& field : fields) out.push_back(&field);
  return out;
}

Json EventSchema(const EventEntry& event) {
  std::vector<const Field*> fields = Pointers(Envelope());
  // A field of the event replaces the one of the logic with the same name.
  const auto own = [&event](const std::string& name) {
    return std::any_of(event.fields.begin(), event.fields.end(), [&name](const Field& f) { return f.name == name; });
  };
  if (event.emitter == "logic") {
    for (const auto& field : LogicFields()) {
      if (!own(field.name)) fields.push_back(&field);
    }
  }
  for (const auto& field : event.fields) fields.push_back(&field);
  // A field of a reason comes only with that reason: it is always there where every reason brings it.
  const auto always = [&event](const std::string& name) {
    return std::all_of(event.reasons.begin(), event.reasons.end(), [&name](const ReasonEntry& reason) {
      return !reason.when.empty() || std::any_of(reason.fields.begin(), reason.fields.end(), [&name](const Field& f) {
        return f.name == name && f.required;
      });
    });
  };
  std::vector<Field> of_reasons;
  for (const auto& reason : event.reasons) {
    for (Field field : reason.fields) {
      field.required = field.required && always(field.name);
      of_reasons.push_back(std::move(field));
    }
  }
  for (const auto& field : of_reasons) fields.push_back(&field);
  Json schema = Object(event.text, fields, true);
  schema["properties"]["type"] = {{"const", event.type}, {"description", Envelope()[2].text}};
  if (!event.reasons.empty() && schema["properties"].contains("reason")) {
    Json codes = Json::array();
    for (const auto& reason : event.reasons) {
      if (std::find(codes.begin(), codes.end(), reason.code) == codes.end()) codes.push_back(reason.code);
    }
    schema["properties"]["reason"]["enum"] = codes;
  }
  schema["x-emitter"] = event.emitter;
  return schema;
}

// An event of the planner from its part of the schema: the envelope with its own fields.
Json PlannerEventSchema(const std::string& type, const Json& part) {
  Json schema = Object(part.value("description", ""), Pointers(Envelope()), true);
  schema["properties"]["type"] = {{"const", type}, {"description", Envelope()[2].text}};
  // Bound first: a range over items() of a temporary would outlive it.
  const Json properties = part.value("properties", Json::object());
  for (const auto& [name, property] : properties.items()) {
    if (!schema["properties"].contains(name)) schema["properties"][name] = property;
  }
  const Json required = part.value("required", Json::array());
  for (const auto& name : required) schema["required"].push_back(name);
  schema["x-emitter"] = "planner";
  return schema;
}

Json Reasons(const EventEntry& event) {
  Json out = Json::object();
  for (const auto& reason : event.reasons) {
    if (!reason.when.empty()) {
      // A rating only for these field values; the plain entry of the code carries it under "when".
      Json when = reason.when;
      when["severity"] = reason.severity;
      when["resume"] = reason.resume;
      out[reason.code]["when"].push_back(when);
      continue;
    }
    Json fields = Json::object();
    for (const auto& field : reason.fields) fields[field.name] = field.unit;
    Json entry = {{"severity", reason.severity}, {"resume", reason.resume}, {"description", reason.text},
                  {"fields", fields}, {"class", reason.cls}};
    if (event.type == "SETUP_STEP") entry["closes"] = reason.closes;
    if (!reason.texts.empty()) entry["texts"] = Texts(reason.texts);
    if (out.contains(reason.code) && out[reason.code].contains("when")) entry["when"] = out[reason.code]["when"];
    out[reason.code] = entry;
  }
  return out;
}

// Every object with its keys in order, so the file only changes where the catalog does.
Json Sorted(const Json& value) {
  if (value.is_array()) {
    Json out = Json::array();
    for (const auto& item : value) out.push_back(Sorted(item));
    return out;
  }
  if (!value.is_object()) return value;
  std::vector<std::string> keys;
  for (const auto& [key, item] : value.items()) keys.push_back(key);
  std::sort(keys.begin(), keys.end());
  Json out = Json::object();
  for (const auto& key : keys) out[key] = Sorted(value[key]);
  return out;
}

Field Text(std::string name, std::string text, bool required) {
  return {std::move(name), Type::kString, "", required, std::move(text), {}, false, {}, ""};
}

const Field kActionId =
    Text("action_id", "What the app sends on action: <prefix>/<id> with openmower_names, else the own id", true);
const Field kActionName = Text("action_name", "Name to show", true);
const Field kActionEnabled = {"enabled", Type::kInteger, "", true, "1 when the action works now, else 0", {}, false, {}, ""};

Json BuildSchema(const Json& planner) {
  Json defs = Json::object();
  defs["robot_state"] = Object("robot_state/json, live without retain: the state of the mower for the app", Pointers(RobotState()),
                               true);
  Json one_of = Json::array();
  Json known = Json::array();
  Json reasons = Json::object();
  for (const auto& event : Events()) {
    defs["event." + event.type] = EventSchema(event);
    one_of.push_back({{"$ref", "#/$defs/event." + event.type}});
    known.push_back(event.type);
    if (!event.reasons.empty()) reasons[event.type] = Reasons(event);
  }
  for (const auto& group : Refusals()) reasons[group.type] = Reasons(group);
  // The data of a refusal, whatever its group: the fields of COMMAND_REFUSED and, open, those of its reason; required
  // only what every group requires. A group without event lists the reasons of a status and is no refusal.
  const auto field_of = [](const EventEntry& group, const std::string& name) {
    const auto found = std::find_if(group.fields.begin(), group.fields.end(),
                                    [&name](const Field& field) { return field.name == name; });
    return found == group.fields.end() ? nullptr : &*found;
  };
  std::vector<Field> refusal = Refusals().front().fields;
  for (auto& field : refusal) {
    field.required = std::all_of(Refusals().begin(), Refusals().end(), [&](const EventEntry& group) {
      if (!field_of(group, "event")) return true;
      const Field* same = field_of(group, field.name);
      return same && same->required;
    });
  }
  defs["refusal"] = Object("data of the -32600 of a refused command; event names the group of its reason in x-reasons",
                           Pointers(refusal), false);
  if (planner.is_object()) {
    const Json events = planner.value("events", Json::object());
    for (const auto& [type, part] : events.items()) {
      defs["event." + type] = PlannerEventSchema(type, part);
      one_of.push_back({{"$ref", "#/$defs/event." + type}});
      known.push_back(type);
      if (part.contains("x-reasons")) reasons[type] = part["x-reasons"];
    }
    const Json topics = planner.value("topics", Json::object());
    for (const auto& [topic, schema] : topics.items()) {
      defs["topic." + topic] = schema;
    }
  }
  Json other = Object("An event of a type this version does not know, from the planner or a newer OS: only the "
                      "envelope is fixed",
                      Pointers(Envelope()), false);
  other["properties"]["type"]["not"] = {{"enum", known}};
  defs["event.other"] = other;
  one_of.push_back({{"$ref", "#/$defs/event.other"}});
  defs["event"] = {{"description", "events/json: one event, of a known type or only with the envelope"},
                   {"oneOf", one_of}};
  Json commands = Json::object();
  for (const auto& command : Commands()) {
    defs[command.name + ".params"] = Object("The params of " + command.name, Pointers(command.params), true);
    defs[command.name + ".result"] = Object("The result of " + command.name, Pointers(command.result), true);
    Json actions = Json::array();
    for (const auto& entry : command.actions) {
      actions.push_back({{"id", ActionId(command, entry)}, {"action", entry.action}, {"params", entry.params}});
    }
    commands[command.name] = {{"description", command.text},
                              {"params", "#/$defs/" + command.name + ".params"},
                              {"result", "#/$defs/" + command.name + ".result"},
                              {"refused", command.refused.empty() ? Json() : Json(command.refused)},
                              {"action", command.actions.empty() ? Json() : Json(command.actions[0].action)},
                              {"actions", actions}};
  }
  Json methods = Json::object();
  for (const auto& command : Commands()) {
    methods[command.name] = {{"node", NodeOf(command.name)},
                             {"description", command.text},
                             {"params", "#/$defs/" + command.name + ".params"},
                             {"result", "#/$defs/" + command.name + ".result"},
                             {"offered", command.offered},
                             {"home_only", HomeOnly(command.name)}};
  }
  for (const auto& method : Methods()) {
    Json params = Property(method.params);
    params["description"] = "The params of " + method.name + ": " + method.params.text;
    Json result = Property(method.result);
    result["description"] = "The result of " + method.name + ": " + method.result.text;
    defs[method.name + ".params"] = params;
    defs[method.name + ".result"] = result;
    methods[method.name] = {{"node", method.node},
                            {"description", method.text},
                            {"params", "#/$defs/" + method.name + ".params"},
                            {"result", "#/$defs/" + method.name + ".result"},
                            {"offered", method.offered},
                            {"home_only", HomeOnly(method.name)}};
  }
  // actions/json: start_mowing carries the reason of MOWING_REFUSED it would get, only while it is off.
  Json start_reasons = Json::array();
  for (const auto& reason : FindEvent("MOWING_REFUSED")->reasons) {
    if (std::find(start_reasons.begin(), start_reasons.end(), reason.code) == start_reasons.end()) {
      start_reasons.push_back(reason.code);
    }
  }
  Field action_reason = Text("reason",
                             "Only at mower_logic:idle/start_mowing while enabled is 0: the reason of MOWING_REFUSED a "
                             "start would get now, without its numbers. Shown only, the start checks again",
                             false);
  Json action = Object("An action of actions/json",
                       {&kActionId, &kActionName, &kActionEnabled, &action_reason}, true);
  action["properties"]["reason"]["enum"] = start_reasons;
  defs["actions"] = {{"type", "array"},
                     {"description", "actions/json, retained: the actions the app offers, with whether they work now"},
                     {"items", action}};
  Json sensors = Json::object();
  for (const auto& sensor : Sensors()) {
    const auto entry = [&sensor](const std::string& name) {
      return Json{{"name", name},           {"unit", sensor.unit},
                  {"kind", sensor.text ? "text" : "number"}, {"source", sensor.source},
                  {"description", sensor.description},       {"key", sensor.id}};
    };
    sensors[sensor.id] = entry(sensor.name);
    if (!sensor.openmower_id.empty()) sensors[sensor.openmower_id] = entry(sensor.openmower_name);
  }
  Json settings = Json::object();
  for (const auto& setting : LogicSettings()) {
    settings[setting.name] = {{"type", setting.integer ? "integer" : "number"}, {"min", setting.min},
                              {"max", setting.max}, {"default", setting.def}, {"unit", setting.unit},
                              {"description", setting.text}};
    if (!setting.values.empty()) settings[setting.name]["values"] = setting.values;
  }
  Json geometry = Json::object();
  for (const auto& key : GeometryKeys()) {
    Json entry = {{"type", key.shape ? "shape" : key.points ? "points" : "number"},
                  {"unit", key.unit},
                  {"settable", key.settable},
                  {"settable_by_platform", key.settable_by_platform},
                  {"calibrated", key.calibrated},
                  {"description", key.text}};
    if (!key.points && !key.shape) {
      entry["min"] = key.min;
      entry["max"] = key.max;
      entry["relative"] = key.relative;
    }
    geometry[key.name] = entry;
  }
  Json log_words = Json::object();
  Json ready_reasons = Json::array({nullptr});
  for (const auto& word : ScheduleLogWords()) {
    log_words[word.word] = {{"description", word.text},
                            {"detail", word.detail.empty() ? Json() : Json(word.detail)},
                            {"more", word.more.empty() ? Json() : Json(word.more)},
                            {"push", word.push}};
    if (word.ready) ready_reasons.push_back(word.word);
  }
  {
    const Field state = SetupState();
    defs["setup"] = Object("setup/json, retained where the platform has a step list: the state of the setup program, "
                           "sent with every change and at most twice a second while a step runs; the same as "
                           "setup.get",
                           Pointers(state.fields), true);
  }
  defs["stop"] = {
      {"type", "object"},
      {"description",
       "mowbite/stop, writable without a login: stops the mower like STOP at the mower, unless it is proven at rest "
       "(standing, blade still, no job; then nothing is latched, a mower that waits to go on with its job or for the "
       "start of a plan no longer does, and its drive home from the lawn is put off). Any text stops; one with a valid client gets the answer on mowbite/stop/response/<client>. Only emergency.reset or STOP held at the mower end the stop. Not a "
       "replacement for STOP at the mower: without broker, bridge or answer nothing is known to have stopped"},
      {"required", {"client"}},
      {"properties",
       {{"client", {{"type", "string"}, {"pattern", "^[A-Za-z0-9._-]{1,64}$"}}}}}};
  defs["stop_response"] = {
      {"type", "object"},
      {"description",
       "mowbite/stop/response/<client>, live without retain: stopped once hw/status shows the latch, at_rest when the "
       "mower was proven at rest and nothing was latched. No answer within 2 s: the stop is not known to have "
       "arrived"},
      {"required", {"stopped", "t"}},
      {"additionalProperties", false},
      {"properties",
       {{"stopped", {{"type", "boolean"}}},
        {"at_rest", {{"type", "boolean"}, {"const", true}, {"description", "Only with stopped false"}}},
        {"t", {{"type", "number"}, {"description", "Unix time of the answer in s"}}}}}};
  defs["schedule_ready"] = {
      {"type", "object"},
      {"description",
       "mowbite/schedule/ready, retained while a start of the schedule is to come, empty once none is: whether the "
       "next start would go with the states of now. Shown only, the start checks again; the weather is not asked"},
      {"required", {"ok", "reason"}},
      {"additionalProperties", false},
      {"properties",
       {{"ok", {{"type", "boolean"}}},
        {"reason",
         {{"type", {"string", "null"}},
          {"enum", ready_reasons},
          {"description", "null with ok, else the word schedule.log would write, see x-schedule-log"}}}}}};
  defs["sound_talk"] = {
      {"type", "object"},
      {"description",
       "mowbite/sound/talk, retained while someone of the app talks over the speaker of the mower (talk.start), "
       "empty once nobody does; sent again every few seconds"},
      {"required", {"since", "seconds_left"}},
      {"additionalProperties", false},
      {"properties",
       {{"since", {{"type", "integer"}, {"description", "Unix time in s of talk.start"}}},
        {"seconds_left", {{"type", "integer"}, {"minimum", 0}, {"description", "s until the talk ends at the latest"}}}}}};
  Json bits = Json::array();
  for (const auto& bit : EmergencyBits()) {
    Json entry = {{"bit", bit.bit}, {"name", bit.name}, {"description", bit.text}, {"class", bit.cls}};
    if (!bit.texts.empty()) entry["texts"] = Texts(bit.texts);
    bits.push_back(entry);
  }
  Json schema = {{"$schema", "https://json-schema.org/draft/2020-12/schema"},
                 {"$id", "urn:mowbite-os:api:" + std::to_string(kApi)},
                 {"title", "MowBite OS app interface"},
                 {"description",
                  "robot_state, actions, events and RPC methods of MowBite OS over MQTT, as system.api gives them; "
                  "made from the code, objects sorted by key. x-reasons has severity, resume and class (cause: it "
                  "explains the event, symptom: it only names the outcome) of every reason by event (COMMAND_REFUSED "
                  "and REQUEST_REFUSED only in refusals; when: another rating for these "
                  "field values; texts: name, help and fix by language; an enum field may carry the same by value as "
                  "x-texts), x-emergency-bits the bits of "
                  "emergency with their class, x-commands the commands with params, result, the event of their "
                  "refusal and the actions "
                  "that do the same (id: the own id, in actions/json and on action without openmower_names; action: "
                  "the id with openmower_names; action takes both in either mode), x-methods every RPC method of "
                  "the OS with its node (planner.* are the planner's, "
                  "sim.* only in the simulation) and home_only, true where rpc/remote/<client>/request refuses it, "
                  "x-sensors the sensors by id and key (an id with "
                  "openmower_names has the key of its own id), x-topics the topic filters a signed-in client may "
                  "read once the login is armed, x-settings the settings of params.set "
                  "with the ranges of the OS (in params/json and the answer of params.set under /mower_logic with "
                  "openmower_names, else under /logic), x-geometry the keys of robot.geometry, x-schedule-log the "
                  "words of "
                  "schedule.log with what detail and more hold (null: always null), x-setup the setup program. x-api "
                  "counts every change, "
                  "x-api-break only the breaks: a method, field, event, reason or topic gone or renamed, a type or "
                  "meaning changed, a parameter newly required, fewer values taken in a request, an event a client "
                  "waits for no longer sent. All else only adds; a client goes with every x-api of its x-api-break "
                  "from the one it needs on."},
                 {"x-api", kApi},
                 {"x-api-break", kApiBreak},
                 {"x-owner", kOwner},
                 {"$defs", defs},
                 {"x-reasons", reasons},
                 {"x-emergency-bits", bits},
                 {"x-commands", commands},
                 {"x-methods", methods},
                 {"x-sensors", sensors},
                 {"x-topics", ReadableTopics()},
                 {"x-settings", settings},
                 {"x-geometry", geometry},
                 {"x-schedule-log", log_words},
                 {"x-setup", SetupCatalog()}};
  if (planner.is_object()) schema["x-planner"] = {{"version", planner.value("version", 0)}};
  return Sorted(schema);
}

std::set<std::string> Types(const Json& schema) {
  std::set<std::string> types;
  if (!schema.contains("type")) return types;
  if (schema["type"].is_string()) types.insert(schema["type"].get<std::string>());
  if (schema["type"].is_array()) {
    for (const auto& type : schema["type"]) types.insert(type.get<std::string>());
  }
  return types;
}

bool Contains(const Json& list, const Json& value) {
  return list.is_array() && std::find(list.begin(), list.end(), value) != list.end();
}

// What newer takes away from older at this place; params are what clients send, the rest what the OS sends.
void Compare(const Json& older, const Json& newer, const std::string& path, bool params,
             std::vector<std::string>* out) {
  if (!older.is_object()) return;
  if (!newer.is_object()) {
    out->push_back(path + ": no longer a schema");
    return;
  }
  const std::set<std::string> old_types = Types(older);
  const std::set<std::string> new_types = Types(newer);
  for (const auto& type : old_types) {
    // A parameter may widen from integer to number, a result not: the client would get what it cannot read.
    if (!new_types.count(type) && !(params && type == "integer" && new_types.count("number"))) {
      out->push_back(path + ": type " + type + " gone");
    }
  }
  // A result may not bring a type the client could not read before.
  if (!params && !old_types.empty()) {
    for (const auto& type : new_types) {
      if (!old_types.count(type)) out->push_back(path + ": type " + type + " new");
    }
  }
  // Limits: parameters may only loosen them, results only tighten them.
  for (const auto& [key, lower] : {std::pair<const char*, bool>{"minimum", true}, {"minLength", true},
                                   {"minItems", true}, {"maximum", false}, {"maxLength", false},
                                   {"maxItems", false}}) {
    const bool had = older.contains(key) && older[key].is_number();
    const bool has = newer.contains(key) && newer[key].is_number();
    const double before = had ? older[key].get<double>() : 0.0;
    const double now = has ? newer[key].get<double>() : 0.0;
    const bool tighter = has && (!had || (lower ? now > before : now < before));
    const bool wider = had && (!has || (lower ? now < before : now > before));
    if (params ? tighter : wider) out->push_back(path + ": " + key + (params ? " tighter" : " wider"));
  }
  if (params && newer.contains("pattern") && (!older.contains("pattern") || older["pattern"] != newer["pattern"])) {
    out->push_back(path + ": pattern newly set or changed");
  }
  if (older.contains("x-unit") && newer.value("x-unit", Json()) != older["x-unit"]) {
    out->push_back(path + ": unit changed");
  }
  if (older.contains("const") && (!newer.contains("const") || newer["const"] != older["const"])) {
    out->push_back(path + ": const changed");
  }
  if (older.contains("enum") && newer.contains("enum")) {
    for (const auto& value : older["enum"]) {
      if (!Contains(newer["enum"], value)) out->push_back(path + ": value " + value.dump() + " gone");
    }
  }
  if (params && !older.contains("enum") && newer.contains("enum")) out->push_back(path + ": values newly limited");
  if (older.contains("properties")) {
    const Json& now = newer.value("properties", Json::object());
    for (const auto& [name, property] : older["properties"].items()) {
      if (!now.contains(name)) {
        out->push_back(path + "." + name + ": gone");
        continue;
      }
      Compare(property, now[name], path + "." + name, params, out);
    }
  }
  const Json old_required = older.value("required", Json::array());
  const Json new_required = newer.value("required", Json::array());
  if (params) {
    for (const auto& name : new_required) {
      if (!Contains(old_required, name)) out->push_back(path + "." + name.get<std::string>() + ": newly required");
    }
    if (older.value("additionalProperties", true) != false && newer.value("additionalProperties", true) == false) {
      out->push_back(path + ": no longer takes other fields");
    }
  } else {
    for (const auto& name : old_required) {
      if (!Contains(new_required, name)) {
        out->push_back(path + "." + name.get<std::string>() + ": no longer always there");
      }
    }
  }
  if (older.contains("items")) Compare(older["items"], newer.value("items", Json()), path + "[]", params, out);
  if (older.contains("oneOf")) {
    for (const auto& choice : older["oneOf"]) {
      if (!Contains(newer.value("oneOf", Json::array()), choice)) out->push_back(path + ": " + choice.dump() + " gone");
    }
  }
}

// Corrections of older schemas that promised what the OS never held: no break against the versions before since.
// below: the entry is a path that ends with a dot and covers every problem under it, not a name that only starts
// the same. Any other entry only through the Master (23.11.).
struct Correction {
  const char* problem;
  int since;
  const char* why;
  bool below = false;
};
// Master 19.12.: the last published OS (os-cc779cea) had api 100, api 104 to 112 were in no release, the app shows
// the box of the repeater from 113 on.
constexpr char kGuestWlanGone[] =
    "the repeater replaced the guest WLAN of api 104 to 112, which was in no release (last published OS os-cc779cea, "
    "api 100); the app shows the box from 113 on";
constexpr char kOneReason[] = "only some of its reasons bring it";
constexpr Correction kCorrections[] = {
    {"refusal.state: no longer always there", 54, "SOUND_, CAMERA_ and UPDATE_REFUSED never sent it"},
    {"refusal.sub_state: no longer always there", 54, "SOUND_, CAMERA_ and UPDATE_REFUSED never sent it"},
    {"refusal.severity: no longer always there", 54, "SOUND_, CAMERA_ and UPDATE_REFUSED never sent it"},
    {"refusal.resume: no longer always there", 54, "SOUND_, CAMERA_ and UPDATE_REFUSED never sent it"},
    {"setup.image.result.size: minimum wider", 54, "the whole image was held to the size of a piece"},
    {"setup.image.result.size: maximum wider", 54, "the whole image was held to the size of a piece"},
    {"event.DOCKING_FAILED.limit: unit changed", 5, "api 4 fixed A, the limit has the unit of its value"},
    {"setup.platforms.result.platforms[].image: type string gone", 60, "never filled before"},
    {"setup.platforms.result.platforms[].image: type object new", 60, "never filled before"},
    {"setup.platforms.result.platforms[].image: type null new", 60, "never filled before"},
    {"update.status.result.components[].available.blocked.t: type null new", 15,
     "a reason reckoned from the installed OS has no time"},
    {"update.check.result.components[].available.blocked.t: type null new", 15,
     "a reason reckoned from the installed OS has no time"},
    {"update.start.result.components[].available.blocked.t: type null new", 15,
     "a reason reckoned from the installed OS has no time"},
    {"update.abort.result.components[].available.blocked.t: type null new", 15,
     "a reason reckoned from the installed OS has no time"},
    {"update.rollback.result.components[].available.blocked.t: type null new", 15,
     "a reason reckoned from the installed OS has no time"},
    {"update.set_auto.result.components[].available.blocked.t: type null new", 15,
     "a reason reckoned from the installed OS has no time"},
    {"host.hotspot_get.result.", 113, kGuestWlanGone, true},
    {"host.hotspot_set.params.", 113, kGuestWlanGone, true},
    {"host.hotspot_set.result.", 113, kGuestWlanGone, true},
    {"x-reasons.HOTSPOT.ADDRESS_CLASH: gone", 113, kGuestWlanGone},
    {"event.DOCKING.minutes: no longer always there", 123, kOneReason},
    {"event.DOCKING.paused_reason: no longer always there", 123, kOneReason},
    {"event.MANUAL_BLADE_OFF.cause: no longer always there", 123, kOneReason},
    {"event.TALK_ENDED.detail: no longer always there", 123, kOneReason},
};

bool Corrected(const std::string& problem, int older_api) {
  return std::any_of(std::begin(kCorrections), std::end(kCorrections), [&](const Correction& c) {
    const std::string path = c.problem;
    const bool matches = c.below ? path.back() == '.' && problem.size() > path.size() &&
                                       problem.compare(0, path.size(), path) == 0
                                 : problem == path;
    return matches && older_api < c.since;
  });
}

bool EndsWith(const std::string& text, const std::string& end) {
  return text.size() >= end.size() && text.compare(text.size() - end.size(), end.size(), end) == 0;
}

}  // namespace

const Json& Schema() {
  static const Json schema = BuildSchema(PlannerPart());
  return schema;
}

Json SchemaWithPlanner(const Json& planner) {
  return BuildSchema(planner);
}

int ApiBreakOf(const Json& schema) {
  return schema.value("x-api-break", 1);
}

std::vector<std::string> CheckAdditive(const Json& older, const Json& newer) {
  std::vector<std::string> out;
  const Json& old_defs = older.value("$defs", Json::object());
  const Json& new_defs = newer.value("$defs", Json::object());
  for (const auto& [name, schema] : old_defs.items()) {
    if (!new_defs.contains(name)) {
      out.push_back(name + ": gone");
      continue;
    }
    Compare(schema, new_defs[name], name, EndsWith(name, ".params"), &out);
  }
  const Json& new_reasons = newer.value("x-reasons", Json::object());
  const Json old_reasons = older.value("x-reasons", Json::object());
  for (const auto& [event, codes] : old_reasons.items()) {
    for (const auto& [code, entry] : codes.items()) {
      if (!new_reasons.contains(event) || !new_reasons[event].contains(code)) {
        out.push_back("x-reasons." + event + "." + code + ": gone");
      }
    }
  }
  const Json& new_bits = newer.value("x-emergency-bits", Json::array());
  const Json old_bits = older.value("x-emergency-bits", Json::array());
  for (const auto& bit : old_bits) {
    const bool kept = std::any_of(new_bits.begin(), new_bits.end(), [&bit](const Json& now) {
      return now.value("bit", -1) == bit.value("bit", -2) && now.value("name", "") == bit.value("name", "");
    });
    if (!kept) out.push_back("x-emergency-bits." + bit.value("name", "?") + ": gone or renamed");
  }
  // Ratings in x-reasons may change; what an app may call or read may not go.
  for (const char* section :
       {"x-commands", "x-methods", "x-settings", "x-geometry", "x-sensors", "x-schedule-log", "x-setup"}) {
    const Json& now = newer.value(section, Json::object());
    const Json before = older.value(section, Json::object());
    for (const auto& [name, entry] : before.items()) {
      if (!now.contains(name)) out.push_back(std::string(section) + "." + name + ": gone");
    }
  }
  // Settings and dimensions: a value an app sent before stays allowed and keeps its meaning.
  for (const char* section : {"x-settings", "x-geometry"}) {
    const Json& now = newer.value(section, Json::object());
    const Json before = older.value(section, Json::object());
    for (const auto& [name, entry] : before.items()) {
      if (!now.contains(name) || !entry.is_object() || !now[name].is_object()) continue;
      const Json& then = entry;
      const Json& is = now[name];
      const std::string at = std::string(section) + "." + name;
      for (const char* key : {"type", "unit", "relative"}) {
        if (then.contains(key) && is.value(key, Json()) != then[key]) out.push_back(at + ": " + key + " changed");
      }
      if (then.value("settable", false) == true && is.value("settable", false) != true) {
        out.push_back(at + ": no longer settable");
      }
      if (then.contains("min") && then["min"].is_number() &&
          (!is.contains("min") || !is["min"].is_number() || is["min"].get<double>() > then["min"].get<double>())) {
        out.push_back(at + ": min tighter");
      }
      if (then.contains("max") && then["max"].is_number() &&
          (!is.contains("max") || !is["max"].is_number() || is["max"].get<double>() < then["max"].get<double>())) {
        out.push_back(at + ": max tighter");
      }
    }
  }
  // A sensor keeps its key, kind and unit.
  {
    const Json& now = newer.value("x-sensors", Json::object());
    const Json before = older.value("x-sensors", Json::object());
    for (const auto& [name, entry] : before.items()) {
      if (!now.contains(name) || !entry.is_object() || !now[name].is_object()) continue;
      for (const char* key : {"key", "kind", "unit"}) {
        if (entry.contains(key) && now[name].value(key, Json()) != entry[key]) {
          out.push_back("x-sensors." + name + ": " + key + " changed");
        }
      }
    }
  }
  // The topics an app may read stay readable.
  const Json& topics = newer.value("x-topics", Json::array());
  for (const auto& topic : older.value("x-topics", Json::array())) {
    if (!Contains(topics, topic)) out.push_back("x-topics." + topic.get<std::string>() + ": gone");
  }
  // HA and the app steer by the action ids of a command: each stays with its action and params.
  const Json& commands = newer.value("x-commands", Json::object());
  const Json older_commands = older.value("x-commands", Json::object());
  for (const auto& [name, entry] : older_commands.items()) {
    if (!commands.contains(name)) continue;
    const Json& now = commands[name].value("actions", Json::array());
    for (const auto& action : entry.value("actions", Json::array())) {
      const std::string id = action.value("id", action.value("action", "?"));
      const auto same_id = std::find_if(now.begin(), now.end(), [&action](const Json& a) {
        return action.contains("id") ? a.value("id", "") == action.value("id", "")
                                     : a.value("action", "") == action.value("action", "");
      });
      if (same_id == now.end()) {
        out.push_back("x-commands." + name + ": action " + id + " gone");
      } else if (same_id->value("action", "") != action.value("action", "") ||
                 (action.contains("params") && same_id->value("params", Json()) != action["params"])) {
        out.push_back("x-commands." + name + ": action " + id + " changed");
      }
    }
  }
  const int older_api = older.value("x-api", 0);
  const auto corrected = [older_api](const std::string& problem) { return Corrected(problem, older_api); };
  out.erase(std::remove_if(out.begin(), out.end(), corrected), out.end());
  return out;
}

}  // namespace mowbite_api

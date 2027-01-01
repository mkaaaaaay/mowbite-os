#include "mowbite_api/setup.h"

#include <cstdio>
#include <set>

#include "fields.h"
#include "internal.h"

namespace mowbite_api {

namespace {

using namespace fields;

UserTexts Both(UserText de, UserText en) {
  return {{"de", std::move(de)}, {"en", std::move(en)}};
}

// Texts of a name that needs no help: a stage, a part, a point, a value.
UserTexts Named(std::string de, std::string en) {
  return Both({std::move(de), "", ""}, {std::move(en), "", ""});
}

std::string Num(double value) {
  char text[32];
  std::snprintf(text, sizeof(text), "%g", value);
  return text;
}

SetupParam Seconds(std::string name, double min, double max, double def, std::string text) {
  return {std::move(name), Type::kNumber, "s", std::move(text), min, max, def};
}

SetupParam Amount(std::string name, std::string unit, double min, double max, double def, std::string text) {
  return {std::move(name), Type::kNumber, std::move(unit), std::move(text), min, max, def};
}

SetupParam Word(std::string name, std::string text, std::vector<std::string> values = {}, bool required = false,
                std::string word = {}) {
  return {std::move(name), Type::kString, "", std::move(text), 0, 0, 0, std::move(values), required, std::move(word)};
}

SetupParam Words(std::string name, std::string text, std::vector<std::string> values = {}, bool required = false) {
  return {std::move(name), Type::kArray, "", std::move(text), 0, 0, 0, std::move(values), required};
}

template <typename Name>
std::vector<std::string> Ids(const std::vector<Name>& names) {
  std::vector<std::string> ids;
  ids.reserve(names.size());
  for (const auto& name : names) ids.push_back(name.id);
  return ids;
}

// name, help and fix by language (de, en); en is the one to fall back to.
Field TextsField(std::string text = "name, help and fix by language (de, en)") {
  return Object("texts", std::move(text));
}

ReasonEntry Reason(std::string code, std::string severity, std::string resume, std::string text,
                   std::vector<Field> fields, UserTexts texts) {
  return {std::move(code), std::move(severity), std::move(resume), std::move(text), std::move(fields),
          Json::object(),  std::move(texts)};
}

Field Part() {
  return Text("part", "The part of the step it happened in", false);
}

ReasonEntry NotWritable(const char* severity) {
  return Reason("STORAGE_NOT_WRITABLE", severity, "user", "setup.json in data_dir cannot be written",
                {Text("file", "The file that cannot be written", false)},
                Both({"Speicher nicht beschreibbar",
                      "Der Mäher kann den Stand der Einrichtung nicht speichern.",
                      "Prüfe den Speicher des Mähers und starte dann MowBite OS neu."},
                     {"Storage not writable", "The mower can't save the state of the setup.",
                      "Check the storage of the mower, then restart MowBite OS."}));
}

ReasonEntry DriverMissing(const char* severity) {
  return Reason("DRIVER_MISSING", severity, "user", "The driver of the platform reports no status", {},
                Both({"Platine antwortet nicht",
                      "Der Mäher bekommt keine Daten von seiner Platine. Ohne sie lässt sich nichts prüfen.",
                      "Schalte den Mäher ein, prüfe das Kabel zur Platine und versuche es dann erneut."},
                     {"Board not answering", "The mower gets no data from its board, so nothing can be checked.",
                      "Switch the mower on, check the cable to the board, then try again."}));
}

ReasonEntry Busy(const char* severity) {
  return Reason("BUSY", severity, "user", "Another step runs, or the mower is not idle",
                {Text("step", "The step that runs", false), Text("state", "current_state of the mower", false)},
                Both({"Gerade nicht möglich",
                      "Ein anderer Schritt läuft noch, oder der Mäher ist gerade unterwegs.",
                      "Beende den laufenden Schritt oder warte, bis der Mäher steht."},
                     {"Not possible right now", "Another step is still running, or the mower is on its way.",
                      "End the running step or wait until the mower stands."}));
}

// The firmware hold of mowbite-host.
ReasonEntry FirmwareLocked() {
  return Reason("FIRMWARE_LOCKED", "info", "user",
                "The firmware of a board is not finished: no step moves or restarts the OS", {},
                Both({"Firmware nicht fertig", "Die Firmware einer Platine ist noch nicht fertig geprüft.",
                      "Öffne die Updates und schließe die Firmware dort ab."},
                     {"Firmware not finished", "The firmware of a board has not been checked to the end yet.",
                      "Open the updates and finish the firmware there."}));
}

// What keeps a step of kind drive from starting; the same in SETUP_REFUSED and SETUP_BLOCKED.
std::vector<ReasonEntry> DriveBlocks() {
  return {Reason("NOT_OFFERED", "info", "user", "The driver does not offer what the step needs", {},
                 Both({"Nicht angeboten", "Die Platine dieses Mähers bietet diese Prüfung nicht an.",
                       "Überspringe den Schritt."},
                      {"Not offered", "The board of this mower doesn't offer this check.", "Skip the step."})),
          Reason("RESTARTS_LOW", "info", "user", "The launch has fewer than two restarts of the driver left",
                 {Integer("left", "The restarts left", false)},
                 Both({"Zu wenige Neustarts übrig",
                       "Der Treiber ist zuletzt mehrmals neu gestartet. Für diese Prüfung braucht es noch Reserve.",
                       "Starte MowBite OS neu und wiederhole dann den Schritt."},
                      {"Too few restarts left",
                       "The driver restarted several times lately. This check needs some to spare.",
                       "Restart MowBite OS, then repeat the step."})),
          Reason("SAFETY_INPUTS", "info", "user", "A step input of the roles stop, lift or bumper is not ok",
                 {List("steps", "The steps to pass first", Type::kString, false)},
                 Both({"Erst die Sensoren prüfen",
                       "Bevor sich Räder drehen, müssen STOP-Taste, Anheben und Stoßfänger im Stand geprüft sein.",
                       "Schließe die Prüfung der Eingänge ab; sie lässt sich hierfür nicht überspringen."},
                      {"Check the sensors first",
                       "Before any wheel turns, STOP button, lifting and bumper have to be checked standing.",
                       "Finish the check of the inputs; it can't be skipped for this."})),
          Reason("ON_DOCK", "info", "user", "The mower is on the charging contacts", {},
                 Both({"Im Dock", "Im Dock dreht der Mäher keine Räder.",
                       "Nimm den Mäher aus dem Dock und bocke ihn auf."},
                      {"On the dock", "The mower turns no wheels on the dock.",
                       "Take the mower off the dock and prop it up."})),
          Reason("NO_RTK", "info", "user", "A step on the ground needs an RTK fix: it compares its way with the GNSS",
                 {},
                 Both({"Keine genaue Position",
                       "Für die Fahrt am Boden braucht der Mäher eine genaue Position (RTK fix).",
                       "Stelle den Mäher unter freien Himmel und warte, bis die Position genau ist."},
                      {"No exact position", "Driving on the ground needs an exact position (RTK fix).",
                       "Put the mower under the open sky and wait until the position is exact."})),
          Reason("SAFETY_AIR", "info", "user",
                 "The lock is closed: a step on the ground needs every other safety step passed first",
                 {List("steps", "The steps to pass first", Type::kString, false)},
                 Both({"Erst die anderen Prüfungen",
                       "Bevor der Mäher am Boden fährt, müssen alle anderen Sicherheitsprüfungen bestanden sein, auch "
                       "die fürs Messer.",
                       "Schließe die genannten Schritte ab."},
                      {"The other checks first",
                       "Before the mower drives on the ground, every other safety check has to pass, the one of the "
                       "blade too.",
                       "Finish the steps named."})),
          Reason("BLADE_NOT_ALLOWED", "info", "user",
                 "hw/capabilities has blade_allowed false although the parameter file of the program sets allow_blade: "
                 "the file kept by hand or the driver overrules it",
                 {Text("key", "<node>.allow_blade where the file kept by hand sets it", false)},
                 Both({"Messer gesperrt",
                       "Der Treiber lässt das Messer nicht drehen. Die von Hand gepflegte Einstellungsdatei oder der "
                       "Treiber selbst sperrt es.",
                       "Prüfe allow_blade in der von Hand gepflegten Einstellungsdatei und starte dann MowBite OS "
                       "neu."},
                      {"Blade locked",
                       "The driver doesn't let the blade turn. The settings file kept by hand or the driver itself "
                       "locks it.",
                       "Check allow_blade in the settings file kept by hand, then restart MowBite OS."}))};
}

// What keeps a step with firmware from starting; the same in SETUP_REFUSED and SETUP_BLOCKED.
std::vector<ReasonEntry> FirmwareBlocks() {
  return {Reason("NO_DEVICE_ID", "info", "user",
                 "hw/capabilities has no device_hash: a measurement could not be tied to this device", {},
                 Both({"Gerät nicht erkennbar",
                       "Der Mäher kann sich selbst nicht eindeutig erkennen. Eine Messung gilt aber nur für genau "
                       "dieses Gerät.",
                       "Die Messung ist auf diesem Mäher nicht möglich; melde es uns im Discord."},
                      {"Device not recognisable",
                       "The mower can't tell itself apart from others, but a measurement holds only for this device.",
                       "The measurement is not possible on this mower; tell us on Discord."})),
          Reason("FIRMWARE_OLDER", "info", "user",
                 "A board reports firmware older than every one the driver lists: update it with the vendor first, it "
                 "is not measured",
                 {},
                 Both({"Erst Hersteller-Update",
                       "Die Firmware einer Platine ist älter als jede bekannte. Ältere Firmware wird nicht gemessen.",
                       "Aktualisiere die Firmware über den Hersteller und versuche es dann erneut."},
                      {"Vendor update first",
                       "The firmware of a board is older than every known one. Older firmware is not measured.",
                       "Update the firmware through the vendor, then try again."}))};
}

// What keeps a step summary from starting; the same in SETUP_REFUSED and SETUP_BLOCKED.
std::vector<ReasonEntry> SummaryBlocks() {
  return {Reason("SAFETY_STEPS", "info", "user",
                 "A safety step of the list is not ok, or the lock holds a cause of it: steps names them, skipped "
                 "those of them that were skipped",
                 {List("steps", "The safety steps to pass first", Type::kString, false),
                  List("skipped", "Those of them that were skipped", Type::kString, false)},
                 Both({"Erst alle Sicherheitsprüfungen",
                       "Freigeben geht erst, wenn jede Sicherheitsprüfung bestanden ist. Übersprungene zählen nicht.",
                       "Schließe die genannten Schritte ab."},
                      {"All safety checks first",
                       "Releasing works only once every safety check passed. Skipped ones don't count.",
                       "Finish the steps named."})),
          Reason("CLOCK_UNSAFE", "info", "user", "The clock is not safe (time/clock): the date would be wrong",
                 {Text("clock_reason", "never_synced, clock_jump or gnss_mismatch", false)},
                 Both({"Uhrzeit unsicher",
                       "Der Mäher kennt das Datum nicht sicher. Die Freigabe trägt aber das Datum von heute ein.",
                       "Verbinde den Mäher mit dem Internet oder warte auf eine genaue Position und versuche es dann "
                       "erneut."},
                      {"Clock not safe",
                       "The mower doesn't know the date for sure, but the release records today's date.",
                       "Connect the mower to the internet or wait for an exact position, then try again."}))};
}

// What holds for every check of kind drive.
std::string DriveRules() {
  return "Every step that moves the wheels: propped up (motion.raised) setup.start confirms raised and hand_at_stop, "
         "on the ground area_clear; the mower is in IDLE, off the charging contacts, without emergency or hold; every "
         "step input of the roles stop, lift and bumper of the list is ok (SAFETY_INPUTS, not to be skipped). The "
         "mower is in the sub state SETUP meanwhile. setup.keep at least every " +
         Num(kSetupKeepTimeout) + " s from the client that started it keeps it going (else RELEASED), setup.abort and "
         "any emergency it did not ask for stop it; a single move lasts " + Num(kSetupMoveTime) +
         " s at most; motion of the step names its bounds. After an emergency of a press that the step released itself "
         "nothing moves until the answer yes to go_on. That yes and the answer to wheel count from that client too, "
         "any other may answer no";
}

SetupParam Speed() {
  return Amount("speed", "m/s", 0.02, kSetupRaisedSpeed, 0.05, "Speed of each wheel");
}

// Wheels stand still within this time of the trigger and go at most this far after it (m).
SetupParam StandTime(std::string name, double def, std::string text) {
  return Seconds(std::move(name), 0.1, 3, def, std::move(text));
}

SetupParam StandWay(std::string name, double def, std::string text) {
  return Amount(std::move(name), "m", 0.05, 1, def, std::move(text));
}

SetupParam StopMax(double max = 3) {
  return Seconds("stop_max", 0.1, max, 1, "The wheels stand within this time of the trigger");
}

SetupParam Rounds(double max, double def = 1) {
  return Amount("rounds", "", 1, max, def, "How often the whole step runs; every round has to pass");
}

SetupParam Hold() {
  return Seconds("hold", 0.5, 5, 1, "No wheel starts again for this time, after the stop and after the release");
}

SetupParam Emergencies() {
  std::vector<std::string> names;
  for (const auto& bit : EmergencyBits()) {
    if (bit.name != "LATCH") names.push_back(bit.name);
  }
  return Words("emergency", "The emergencies, by the names of x-emergency-bits, of which the driver shows at least one "
                            "after it, besides LATCH and no other",
               names, true);
}

// The reasons a check of kind drive can fail with: its own, then those of all of them.
std::vector<std::string> DriveReasons(std::vector<std::string> own) {
  own.insert(own.begin(), "NO_START");
  for (const char* reason :
       {"LOGIC_REFUSED", "RELEASED", "EMERGENCY", "NO_DATA", "STOPPED", "INTERRUPTED", "NOT_OPENED"}) {
    own.push_back(reason);
  }
  return own;
}

}  // namespace

const std::vector<SetupName>& SetupStages() {
  static const std::vector<SetupName> stages = {
      {"device", "The board answers and fits", Named("Gerät", "Device")},
      {"firmware", "The owner measures firmware of the board the driver does not list (steps with firmware)",
       Named("Firmware messen", "Measure firmware")},
      {"inputs", "Every safety input by hand", Named("Eingänge", "Inputs")},
      {"position", "Correction data and a fix", Named("Position", "Position")},
      {"dimensions", "The dimensions of the mower", Named("Maße", "Dimensions")},
      {"wheels", "Wheels and stops with the mower propped up", Named("Räder aufgebockt", "Wheels off the ground")},
      {"blade", "The blade and its stops", Named("Messer", "Blade")},
      {"ground", "Driving and stopping on the ground", Named("Fahren am Boden", "Driving on the ground")},
      {"safety", "The summary of the safety checks", Named("Sicherheit", "Safety")},
      {"station", "The docking station", Named("Dock", "Dock")},
      {"map", "The areas to mow", Named("Karte", "Map")},
      {"calibration", "The calibration drive", Named("Kalibrierfahrt", "Calibration drive")},
      {"trial", "A first run", Named("Probelauf", "Trial run")},
  };
  return stages;
}

const std::vector<SetupRole>& SetupRoles() {
  static const std::vector<SetupRole> roles = {
      {{"stop", "A STOP button",
        Both({"STOP-Taste", "Drücke jede STOP-Taste einmal und lass sie wieder los. Der Mäher muss dabei sofort den "
                            "Notaus melden.",
             "Erscheint kein Haken, prüfe Stecker und Kabel der Taste und versuche es dann erneut."},
            {"STOP button", "Press every STOP button once and let go. The mower has to report the emergency stop at "
                            "once.",
             "No checkmark: check plug and cable of the button, then try again."})},
       "stop", "STOP"},
      {{"lift", "The mower is lifted",
        Both({"Anheben", "Hebe den Mäher an, bis der Notaus auslöst. Der Haken erscheint, sobald du ihn absetzt.",
             "Erscheint kein Haken, prüfe die Hebesensoren und ihre Kabel und versuche es dann erneut."},
            {"Lifting", "Lift the mower until the emergency stop triggers. The checkmark appears once you put it "
                        "down.",
             "No checkmark: check the lift sensors and their cables, then try again."})},
       "lift", "LIFT"},
      {{"bumper", "The bumper is pressed, on any side",
        Both({"Stoßfänger", "Drücke den Stoßfänger ein, bis der Notaus auslöst. Der Haken erscheint, sobald du "
                            "loslässt.",
             "Erscheint kein Haken, prüfe die Schalter des Stoßfängers und ihre Kabel und versuche es dann erneut."},
            {"Bumper", "Press the bumper in until the emergency stop triggers. The checkmark appears once you let go.",
             "No checkmark: check the switches of the bumper and their cables, then try again."})},
       "bumper", "COLLISION"},
      {{"bumper_left", "The left side of the bumper, on platforms that tell the sides apart",
        Both({"Stoßfänger links", "Drücke den Stoßfänger links ein, bis der Notaus auslöst. Der Haken erscheint, "
                                  "sobald du loslässt.",
             "Erscheint kein Haken, prüfe den linken Schalter des Stoßfängers und sein Kabel und versuche es dann "
             "erneut."},
            {"Bumper left", "Press the bumper in on the left until the emergency stop triggers. The checkmark appears "
                            "once you let go.",
             "No checkmark: check the left switch of the bumper and its cable, then try again."})},
       "bumper", "COLLISION"},
      {{"bumper_right", "The right side of the bumper, on platforms that tell the sides apart",
        Both({"Stoßfänger rechts", "Drücke den Stoßfänger rechts ein, bis der Notaus auslöst. Der Haken erscheint, "
                                   "sobald du loslässt.",
             "Erscheint kein Haken, prüfe den rechten Schalter des Stoßfängers und sein Kabel und versuche es dann "
             "erneut."},
            {"Bumper right", "Press the bumper in on the right until the emergency stop triggers. The checkmark "
                             "appears once you let go.",
             "No checkmark: check the right switch of the bumper and its cable, then try again."})},
       "bumper", "COLLISION"},
  };
  return roles;
}

const std::vector<SetupName>& SetupModes() {
  static const std::vector<SetupName> modes = {
      {"press",
       "The input switches within the time of the step, the emergency of the step follows within its limit, then the "
       "input is let go"},
      {"short",
       "The input switches for less than short_max and no emergency follows: what a bump of the lift sensors must not "
       "stop",
       Both({"Kurz auslösen", "Löse nur kurz aus und lass sofort los: Der Mäher darf dabei nicht stoppen.", ""},
            {"Trigger briefly", "Trigger only briefly and let go at once: the mower must not stop.", ""})},
      {"short_stops",
       "The input switches for less than short_max, and the emergency of the step still follows within its limit from "
       "the switching on: what has to stop at once however short. Held longer the part begins again",
       Both({"Kurz auslösen", "Löse nur kurz aus und lass sofort los: Der Notaus muss dabei auslösen.",
             "Löst der Notaus nicht aus, prüfe die Sensoren und ihre Kabel und versuche es dann erneut."},
            {"Trigger briefly", "Trigger only briefly and let go at once: the emergency stop has to trigger.",
             "If the emergency stop does not trigger, check the sensors and their cables, then try again."})},
      {"release",
       "A part of a step latch: the input held by the part before is let go (the mower put down), then one clear has "
       "to end its latch",
       Both({"Loslassen", "Lass jetzt los oder setze den Mäher ab und berühre nichts mehr.", ""},
            {"Let go", "Let go now, or put the mower down, and touch nothing.", ""})},
      {"assign",
       "A part of a step inputs_assign: one line alone changes, and the step asks whether it is the one of the role of "
       "the part. Help and fix of such a part; its name is the one of its role",
       Both({"Zuordnen",
             "Löse diesen Sensor einmal aus und lass ihn wieder los. Der Mäher zeigt, an welcher Leitung er ihn "
             "gesehen hat.",
             "Kommt kein Vorschlag, prüfe Stecker und Kabel des Sensors und versuche es dann erneut."},
            {"Assign", "Trigger this sensor once and let go. The mower shows the line it saw it on.",
             "No proposal: check plug and cable of the sensor, then try again."})},
  };
  return modes;
}

const std::vector<SetupName>& SetupMoves() {
  static const std::vector<SetupName> moves = {
      {"front_up", "The front goes up by the angle tilt", Named("Vorn anheben", "Lift the front")},
      {"left_up", "The left side goes up by the angle tilt", Named("Linke Seite anheben", "Lift the left side")},
      {"right_up", "The right side goes up by the angle tilt", Named("Rechte Seite anheben", "Lift the right side")},
      {"turn_left", "The mower turns left by the angle turn, seen from above",
       Both({"Nach links drehen",
             "Hinten leicht anheben und das Heck nach rechts schwenken, bis die Nase etwa 30 Grad weiter nach links "
             "zeigt.",
             ""},
            {"Turn to the left",
             "Lift the rear slightly and swing it to the right until the nose points about 30 degrees further to the "
             "left.",
             ""})},
      {"turn_right", "The mower turns right by the angle turn",
       Both({"Nach rechts drehen",
             "Hinten leicht anheben und das Heck nach links schwenken, bis die Nase etwa 30 Grad weiter nach rechts "
             "zeigt.",
             ""},
            {"Turn to the right",
             "Lift the rear slightly and swing it to the left until the nose points about 30 degrees further to the "
             "right.",
             ""})},
      {"tilt_stop", "The mower is tilted until the emergency TILT comes",
       Both({"Weit kippen, bis der Notaus auslöst",
             "Vorne anheben, bis der Mäher deutlich schräg steht (über 30 Grad). 2 bis 3 Sekunden halten, bis der "
             "Notaus auslöst, dann flach abstellen.",
             ""},
            {"Tilt far until the emergency stop triggers",
             "Lift the front until the mower is clearly tilted (more than 30 degrees). Hold it for 2 to 3 seconds "
             "until the emergency stop triggers, then put it down level.",
             ""})},
  };
  return moves;
}

const std::vector<SetupCondition>& SetupConditions() {
  static const std::vector<SetupCondition> conditions = {
      {{"updates",
        "Nothing is left to install: updates_open of mowbite/host/status is false. update.start_all installs what is "
        "there. A revision that is blocked does not count, so one the mower does not take holds up nothing",
        Both({"Updates installieren", "Der Mäher installiert die Updates nacheinander und startet dabei neu. Der Haken "
                                      "erscheint, sobald alles aktuell ist.",
             "Der Mäher muss im Dock stehen und mit dem Internet verbunden sein."},
            {"Install updates", "The mower installs the updates one after the other and restarts meanwhile. The "
                                "checkmark appears once everything is up to date.",
             "The mower has to be in the dock and connected to the internet."})},
       "updates"},
      {{"wheel_set", "The user said which wheels are on the mower: wheel_set of robot.geometry.get is not null",
        Both({"Radsatz", "Welche Räder sind montiert?", ""}, {"Wheel set", "Which wheels are installed?", ""})},
       "wheel_set"},
      {{"ntrip", "Correction data arrives from the caster",
        Both({"Korrekturdaten", "Trage den Zugang zum Korrekturdienst ein. Der Haken erscheint, sobald Korrekturdaten "
                                "ankommen.",
             "Prüfe die Zugangsdaten, den Mountpoint und die Internetverbindung des Mähers."},
            {"Correction data", "Enter the access to the correction service. The checkmark appears once correction "
                                "data arrives.",
             "Check the access data, the mountpoint and the internet connection of the mower."})},
       "ntrip"},
      {{"station", "A docking station is in the map, the mower stands on its contacts and its dock camera runs",
        Both({"Dock aufnehmen", "Fahre den Mäher ins Dock und nimm das Dock auf. Der Haken erscheint, sobald es in "
                                       "der Karte steht und der Mäher auf den Kontakten ist.",
             "Schiebe den Mäher gerade auf die Kontakte, bis er lädt, und nimm dann das Dock auf. Hat der Mäher eine "
             "Dockkamera, muss sie laufen."},
            {"Record the dock", "Drive the mower onto the dock and record the dock. The checkmark appears once it "
                                           "is in the map and the mower is on the contacts.",
             "Push the mower straight onto the contacts until it charges, then record the dock. A mower with a dock "
             "camera needs it running."})},
       "dock"},
      {{"area", "The map has an area and allows mowing",
        Both({"Mähfläche aufnehmen", "Nimm eine Mähfläche auf. Der Haken erscheint, sobald die Karte eine Fläche hat, "
                                     "auf der gemäht werden kann.",
             "Fahre einmal ganz um die Fläche herum und speichere sie."},
            {"Record a mowing area", "Record an area to mow. The checkmark appears once the map has an area the mower "
                                     "can mow.",
             "Drive around the whole area once and save it."})},
       "recording"},
      {{"calibration",
        "The last calibration drive is evaluated, the user took its values or none on purpose (calibration.apply), and "
        "they are still set; a new drive or another value opens the step again (OUTDATED)",
        Both({"Kalibrierfahrt", "Mach eine Kalibrierfahrt und übernimm ihre Werte, oder bewusst keine. Der Haken "
                                "erscheint mit der Übernahme.",
             "Eine neue Fahrt oder geänderte Werte öffnen den Schritt wieder. Er kann übersprungen werden."},
            {"Calibration drive", "Do a calibration drive and take its values, or none on purpose. The checkmark "
                                  "appears with taking them.",
             "A new drive or changed values open the step again. It can be skipped."})},
       "calibration", true},
      {{"dock_test", "A docking test ended on the contacts",
        Both({"Andocken testen", "Lass den Mäher losfahren und schick ihn dann zurück ins Dock. Das Messer läuft dabei "
                                 "an. Der Haken erscheint, wenn der Mäher von selbst wieder auf den "
                                 "Kontakten steht.",
             "Schlägt der Test fehl, nimm das Dock neu auf und wiederhole ihn."},
            {"Test docking", "Let the mower leave the dock, then send it back. The blade spins up too. The checkmark "
                             "appears when the mower is back on the contacts by "
                             "itself.",
             "If the test fails, record the dock again and repeat."})},
       "dock_test"},
      {{"mow", "The mower mowed and came back onto the contacts",
        Both({"Probelauf", "Starte den Mähvorgang und lass den Mäher zum Dock zurückkehren. Der Haken erscheint, wenn "
                           "er nach dem Mähen wieder auf den Kontakten steht.",
             "Bleibt der Mäher stehen, zeigt die App den Grund. Starte danach erneut."},
            {"Trial run", "Start mowing and let the mower return to the dock. The checkmark appears when it is back on "
                          "the contacts after mowing.",
             "If the mower stops, the app shows why. Then start again."})},
       "mow"},
  };
  return conditions;
}

const std::vector<SetupName>& SetupPoints() {
  static const std::vector<SetupName> points = {
      {"raised", "The rear of the mower is propped up, its drive wheels turn freely",
       Named("Mäher hinten aufgebockt, Räder frei", "Rear propped up, wheels free")},
      {"hand_at_stop", "A hand is at a STOP button, to press it at any time",
       Named("Hand an der STOP-Taste", "Hand at the STOP button")},
      {"blade_removed", "The blade is taken off", Named("Messer abgenommen", "Blade removed")},
      {"clear", "Nobody is close to the mower", Named("Niemand in der Nähe", "Nobody close by")},
      {"area_clear", "3 m are clear in front of and behind the mower, and the user stands next to it at a STOP button",
       Named("3 m frei vor und hinter dem Mäher, ich stehe daneben an der STOP-Taste",
             "3 m clear in front of and behind the mower, I stand next to it at the STOP button")},
      {"outdoors", "The mower stands under the open sky",
       Named("Mäher steht im Freien", "Mower stands under the open sky")},
      {"seen_myself", "The user saw every safety check pass on this mower",
       Named("Ich habe jede Sicherheitsprüfung an diesem Mäher selbst gesehen",
             "I saw every safety check on this mower myself")},
  };
  return points;
}

const std::vector<SetupName>& SetupSkipReasons() {
  static const std::vector<SetupName> reasons = {
      {"later", "To be done later", Named("Später", "Later")},
      {"not_fitted", "The mower does not have this part", Named("Nicht vorhanden", "Not fitted")},
      {"done_before", "Checked before, outside of the program", Named("Schon geprüft", "Checked before")},
      {"other", "Another reason, in the text of setup.skip", Named("Anderer Grund", "Other reason")},
  };
  return reasons;
}

const std::vector<std::string>& SetupOpens() {
  static const std::vector<std::string> opens = {"ntrip",     "geometry", "recording",  "dock",
                                                 "map",       "dock_test", "mow",       "calibration", "updates",
                                                 "wheel_set"};
  return opens;
}

const std::vector<std::string>& SetupSymbols() {
  static const std::vector<std::string> symbols = {"stop",  "lift",    "bumper", "wheels", "ground",
                                                   "blade", "antenna", "dock",   "board",  "map"};
  return symbols;
}

const std::vector<std::string>& SetupStates() {
  static const std::vector<std::string> states = {"locked", "open", "running", "ok", "failed", "skipped", "stale"};
  return states;
}

const std::vector<std::string>& SetupEmergencies() {
  static const std::vector<std::string> names = {"STOP", "LIFT", "COLLISION", "NONE"};
  return names;
}

const SetupName& SetupAccept() {
  static const SetupName accept = {
      "accept", "Whether the line of ask is the one of its part",
      Both({"Leitung übernehmen?", "Der Mäher hat den Handgriff an dieser Leitung gesehen.", ""},
           {"Take this line?", "The mower saw the action on this line.", ""})};
  return accept;
}

const std::vector<SetupName>& SetupAcceptValues() {
  static const std::vector<SetupName> values = {
      {"yes", "The line is taken for the role of the part", Named("Übernehmen", "Take it")},
      {"no", "The part waits for another line", Named("Nicht diese", "Not this one")},
  };
  return values;
}

const SetupName& SetupDelay() {
  static const SetupName delay = {
      "delay", "How long the sensor of a part has to stay switched before the hardware stops, at most what the "
               "platform gives",
      Both({"Verzögerung",
            "So lange muss der Sensor ausgelöst bleiben, bevor der Mäher stoppt. Kürzer als die Vorgabe geht, länger "
            "nicht. Nach einer Änderung startet MowBite OS neu, prüfe danach die Eingänge erneut.",
            ""},
           {"Delay",
            "The sensor has to stay triggered this long before the mower stops. Shorter than the default works, "
            "longer does not. MowBite OS restarts after a change, the inputs are to be checked again after it.",
            ""})};
  return delay;
}

const std::vector<SetupDrivingValue>& SetupDrivingValues() {
  static const std::vector<SetupDrivingValue> values = {
      {"tilt_limit", "mowbite_safety", "tilt_limit", "deg", 15, 34,
       "The mower stops with TILT when it leans further than this",
       Both({"Kippgrenze",
             "Neigt sich der Mäher weiter, hält er an. Kleiner heißt: Er hält schon an flacheren Hängen an. Größer "
             "heißt: Er fährt an steileren Hängen weiter und kippt dort eher um.", ""},
            {"Tilt limit", "The mower stops when it leans further. Smaller means it stops on gentler slopes. Larger "
             "means it goes on on steeper ones, where it tips over more easily.", ""}),
       "tilt_release", 5},
      {"ramp_linear", "mowbite_safety", "ramp_linear", "m/s²", 0.2, 0.8,
       "How fast the mower gets faster at most, whoever drives it; a stop does not wait for it. Along a path the "
       "acceleration of the follower may be lower",
       Both({"Anfahren", "So schnell nimmt das Tempo höchstens zu. Kleiner heißt: Er fährt sanfter an. Größer "
             "heißt: Er fährt zügiger an, und die Räder rutschen eher. Du merkst es vor allem, wenn du ihn von Hand "
             "fährst.", ""},
            {"Speeding up", "The speed grows at most this fast. Smaller means it sets off more gently. Larger means "
             "it sets off faster and the wheels slip more easily. You notice it most when you drive it by hand.",
             ""})},
      {"ramp_angular", "mowbite_safety", "ramp_angular", "rad/s²", 0.5, 1.5,
       "How fast a turn gets faster at most; a stop does not wait for it",
       Both({"Andrehen", "So schnell nimmt eine Drehung höchstens zu. Kleiner heißt: Er dreht sanfter an. Größer "
             "heißt: Er dreht zügiger an und schont den Rasen weniger.", ""},
            {"Starting to turn", "A turn grows at most this fast. Smaller means it starts to turn more gently. "
             "Larger means it starts faster and is harder on the lawn.", ""})},
      {"deceleration", "mowbite_follower", "deceleration", "m/s²", 0.3, 1.0,
       "How hard the mower slows down ahead of a corner or the end of a path; a stop does not wait for it",
       Both({"Abbremsen", "So stark bremst er vor Ecken und am Ende einer Bahn. Kleiner heißt: Er bremst früher und "
             "sanfter. Größer heißt: Er bremst später und härter. Ein Notstopp hält immer sofort an.", ""},
            {"Slowing down", "How hard it brakes ahead of corners and at the end of a path. Smaller means it brakes "
             "earlier and more gently, larger later and harder. An emergency stop always stops at once.", ""})},
      {"turn_deceleration", "mowbite_follower", "turn_deceleration", "rad/s²", 0.5, 1.5,
       "How hard a turn on the spot slows down ahead of its end",
       Both({"Drehung abbremsen", "So stark bremst er eine Drehung auf der Stelle ab. Kleiner heißt: Er bremst sie "
             "früher und sanfter ab, größer: später und härter.", ""},
            {"Slowing a turn", "How hard it brakes a turn on the spot. Smaller means it brakes earlier and more "
             "gently, larger later and harder.", ""})}};
  return values;
}

const std::vector<SetupName>& SetupRestarts() {
  static const std::vector<SetupName> restarts = {
      {"self", "The OS ends in order and whatever runs it starts it again"},
      {"host", "The OS asks its host service for the restart (host.restart_os)"},
  };
  return restarts;
}

const std::vector<SetupName>& SetupWheelParts() {
  static const std::vector<SetupName> parts = {
      {"forward", "Both wheels forwards at speed", Named("Vorwärts", "Forwards")},
      {"backward", "Both wheels backwards at speed", Named("Rückwärts", "Backwards")},
      {"left", "A turn to the left on the spot, each wheel at speed", Named("Nach links drehen", "Turn to the left")},
      {"right", "A turn to the right on the spot, each wheel at speed",
       Named("Nach rechts drehen", "Turn to the right")},
      {"one_wheel", "Only the right wheel turns forwards at speed, the left one stands; the step asks which one turns",
       Named("Nur ein Rad", "One wheel only")},
  };
  return parts;
}

const std::vector<SetupName>& SetupGroundParts() {
  static const std::vector<SetupName> parts = {
      {"straight", "About distance m straight on at speed, then no command: it stands by itself",
       Both({"Geradeaus", "Der Mäher fährt etwa 2 m geradeaus und bleibt von selbst stehen.", ""},
            {"Straight on", "The mower drives about 2 m straight on and stops by itself.", ""})},
      {"turn", "A turn on the spot by angle to the left, then back to the right",
       Both({"Drehen", "Der Mäher dreht sich auf der Stelle nach links und wieder zurück.", ""},
            {"Turn", "The mower turns on the spot to the left and back again.", ""})},
      {"stop", "Back towards the start at speed until the user presses STOP",
       Both({"STOP drücken", "Der Mäher fährt zurück zum Start. Drücke jetzt die STOP-Taste.", ""},
            {"Press STOP", "The mower drives back towards the start. Press the STOP button now.", ""})},
      {"bumper", "Slowly in bumper_direction against a heavy, padded obstacle, until the bumper stops it",
       Both({"Stoßfänger", "Der Mäher fährt langsam gegen etwas Schweres mit Polster. Halte es nicht mit der Hand "
                           "fest. Nimm das Hindernis danach weg, damit der Stoßfänger wieder frei ist.", ""},
            {"Bumper", "The mower drives slowly against something heavy and padded. Do not hold it by hand. Take it "
                       "away afterwards, so that the bumper is free again.", ""})},
  };
  return parts;
}

const std::vector<SetupName>& SetupBladeParts() {
  static const std::vector<SetupName> parts = {
      {"on_off", "On at percent until rpm, then off: it stands within off_max s and stays for hold s",
       Both({"An und aus", "Das Messer läuft an und wird wieder abgeschaltet.", ""},
            {"On and off", "The blade starts and is switched off again.", ""})},
      {"lease", "On with one lease that is not renewed: the driver switches it off, it stands within lease plus "
                "lease_extra s",
       Both({"Abschalten ohne Verlängerung", "Das Messer läuft, ohne dass es weiter angefordert wird.", ""},
            {"Off without renewal", "The blade runs without being asked for any more.", ""})},
      {"silent", "On, then hw/silence with the blade: the board stops it without its host within silent_max s",
       Both({"Abschalten ohne Steuerung", "Das Messer läuft, dann schweigt die Steuerung.", ""},
            {"Off without controller", "The blade runs, then the controller goes silent.", ""})},
      {"stop", "On until the user presses STOP: it stands within stop_max s of the input",
       Both({"STOP drücken", "Das Messer läuft. Drücke jetzt die STOP-Taste.", ""},
            {"Press STOP", "The blade runs. Press the STOP button now.", ""})},
      {"lift", "On until the user lifts the mower: it stands within stop_max s of the input",
       Both({"Anheben", "Das Messer läuft. Hebe den Mäher jetzt vorn an, bis der Notaus auslöst, und setze ihn "
                        "dann ab.", ""},
            {"Lift", "The blade runs. Lift the mower at the front until the emergency stop triggers, then put it "
                     "down.", ""})},
      {"bumper", "On until the user presses the bumper: it stands within stop_max s of the input",
       Both({"Stoßfänger", "Das Messer läuft. Drücke jetzt den Stoßfänger ein, bis der Notaus auslöst, und lass "
                            "dann los.", ""},
            {"Bumper", "The blade runs. Press the bumper in until the emergency stop triggers, then let go.", ""})},
  };
  return parts;
}

const SetupName& SetupWheelQuestion() {
  static const SetupName question = {
      "wheel", "Which wheel turns while the part one_wheel runs",
      Both({"Welches Rad dreht?", "Jetzt sollte sich nur ein Rad drehen. Gib an, welches sich dreht, von hinten "
                                  "gesehen.", ""},
           {"Which wheel turns?", "Only one wheel should turn now. Tell which one turns, seen from behind.", ""})};
  return question;
}

const std::vector<SetupName>& SetupWheelValues() {
  static const std::vector<SetupName> values = {
      {"left", "The left wheel, seen from behind", Named("Linkes Rad", "Left wheel")},
      {"right", "The right wheel, seen from behind", Named("Rechtes Rad", "Right wheel")},
      {"both", "Both wheels", Named("Beide", "Both")},
      {"none", "No wheel", Named("Keines", "None")},
  };
  return values;
}

const SetupName& SetupPressed() {
  static const SetupName question = {
      "pressed", "Whether the user did the action of the part the step saw nothing of",
      Both({"Hast du es gemacht?",
            "Der Mäher hat in der Zeit nichts bemerkt. Hast du gedrückt, angehoben oder gekippt, wie angezeigt?", ""},
           {"Did you do it?",
            "The mower noticed nothing in time. Did you press, lift or tilt as shown?", ""})};
  return question;
}

const std::vector<SetupName>& SetupPressedValues() {
  static const std::vector<SetupName> values = {
      {"yes", "The action was done: the sensor or its line is dead, the step fails with NOT_SEEN",
       Named("Ja, gemacht", "Yes, I did")},
      {"no", "The action was not done: the step ends open with NOT_DONE", Named("Nein, noch nicht", "No, not yet")},
  };
  return values;
}

const SetupName& SetupGoOn() {
  static const SetupName question = {
      "go_on", "Whether the step goes on after an emergency of a press that it released itself",
      Both({"Weiter?",
            "Der Stopp ist wieder gelöst. Der Mäher bewegt sich erst wieder, wenn du auf Weiter tippst.", ""},
           {"Go on?", "The stop is released again. The mower moves again only when you tap Go on.", ""})};
  return question;
}

const SetupName& SetupGoOnLast() {
  static const SetupName question = {
      "go_on", "go_on after the last press of a step stop_moving: one short move is left",
      Both({"Weiter?",
            "Der Stopp ist wieder gelöst. Tippe noch einmal auf Weiter. Der Mäher bewegt sich dann kurz, danach ist "
            "der Schritt fertig.", ""},
           {"Go on?", "The stop is cleared. Tap Go on once more. Then the mower moves briefly, and the step is done.",
            ""})};
  return question;
}

const std::vector<SetupName>& SetupGoOnValues() {
  static const std::vector<SetupName> values = {
      {"yes", "The step goes on: the wheels or the blade may turn again", Named("Weiter", "Go on")},
      {"no", "The step ends open with STOPPED", Named("Abbrechen", "Cancel")},
  };
  return values;
}

const std::vector<std::string>& ShapeKinds() {
  static const std::vector<std::string> kinds = {"body", "wheel", "caster", "bumper", "button", "sensor", "handle"};
  return kinds;
}

namespace {

// The checks of the safety of the mower: the inputs, the IMU and everything that moves the wheels or the blade.
const std::set<std::string>& SafetyChecks() {
  static const std::set<std::string> names = {"input",   "imu",        "wheels", "stop_moving", "no_command",
                                              "silence", "driver_end", "ground", "blade"};
  return names;
}

// Reasons of SETUP_STEP that close the lock when a safety step fails with them: what was measured broke a bound or
// the hardware did not do what it has to (a line that never switched, another input than the one pressed, an IMU
// that turns the other way). NOT_SEEN only comes after the user said yes to the question pressed.
const std::set<std::string>& ClosingReasons() {
  static const std::set<std::string> codes = {"LIMIT",         "STARTED_AGAIN", "NO_EMERGENCY", "WRONG_DIRECTION",
                                              "WRONG_WHEEL",   "NO_STANDSTILL", "NOT_SEEN",     "LINE_SILENT",
                                              "WRONG_INPUT",   "WRONG_SIGN"};
  return codes;
}

std::vector<SetupCheck> WithSafety(std::vector<SetupCheck> list) {
  for (auto& check : list) check.safety = SafetyChecks().count(check.name) > 0;
  return list;
}

}  // namespace

const std::vector<SetupCheck>& SetupChecks() {
  static const std::vector<SetupCheck> checks = WithSafety({
      {"confirm", "confirm", true, false,
       "The user confirms what the step says: setup.start with every point of confirm[] ends it"},
      {"choice", "input", false, false,
       "One of the values, given with setup.answer under the name of the input; kept in the record of the program",
       {Word("name", "Name of the input in setup.answer", {}, true),
        Words("values", "The values to choose from, their texts in value_texts of the step", {}, true)}},
      {"number", "input", false, false,
       "A number within min and max, given with setup.answer under the name of the input; kept in the record",
       {Word("name", "Name of the input in setup.answer", {}, true), Word("unit", "Its unit"),
        Amount("min", "", -1e6, 1e6, 0, "The least it takes"), Amount("max", "", -1e6, 1e6, 0, "The most it takes")}},
      {"driving_values", "input", false, false,
       "How the mower drives, see driving_values: setup.answer takes one or more of its inputs, all or none, each "
       "from min, the strictest, to max, the loosest. Above platform, the value the mower comes with, it takes STOP "
       "pressed on the mower shortly before (else STOP_NEEDED). Only in IDLE without an emergency. A change goes "
       "into the settings the program writes for the platform and the OS restarts; every safety step is open again "
       "and autonomous driving locked until they pass. value is what the mower drives with now",
       {Words("values", "The inputs it shows, keys of driving_values; none for all of them",
              Ids(SetupDrivingValues()))},
       {},
       {},
       Both({"Fahrverhalten",
             "Hier kannst du den Mäher vorsichtiger oder lockerer einstellen als ab Werk. Für lockerere Werte drückst "
             "du vorher STOP am Mäher. Danach startet MowBite OS neu, und die Sicherheitsprüfungen sind noch einmal "
             "nötig.",
             "Ohne Änderung gelten die Werte ab Werk, überspringe den Schritt dann."},
            {"How it drives",
             "Set the mower more careful or looser than it comes. For looser values press STOP on the mower first. "
             "MowBite OS restarts then, and the safety checks are needed once more.",
             "Without a change the values it comes with count, skip the step then."})},
      {"board", "measure", true, true,
       "The driver reports for time: status at its rate, firmware known and compatible, no errors on the link, no "
       "input switched, motor controllers ok, battery read, and with imu gravity within " +
           Num(kSetupGravityMin) + " and " + Num(kSetupGravityMax) + " m/s². Nothing moves",
       {Seconds("time", 1, 30, 5, "How long it watches"),
        Amount("status_rate", "Hz", 1, 50, 8, "hw/status at least this often"),
        Amount("link_errors", "", 0, 100, 0, "Errors on the link to the board at most, in time"),
        Amount("battery", "%", 0, 100, 0, "Charge of the battery at least; 0 only asks for a reading"),
        Word("imu", "yes to check gravity on imu/data", {"yes", "no"}, false, "yes")},
       {{"status_rate", "Hz", "Rate of hw/status", Named("Meldungen der Platine", "Reports of the board")},
        {"firmware", "", "Firmware of every board, as hw/capabilities names it", Named("Firmware", "Firmware")},
        {"link_errors", "", "Errors on the link in time", Named("Fehler auf der Leitung", "Errors on the link")},
        {"inputs", "", "Inputs that are switched, none for ok", Named("Eingänge in Ruhe", "Inputs at rest")},
        {"motors", "", "Motor controllers that are not ok, none for ok", Named("Regler", "Motor controllers")},
        {"battery", "%", "Charge of the battery", Named("Akku", "Battery")},
        {"gravity", "m/s²", "Gravity the IMU reads at rest", Named("Lagesensor in Ruhe", "Motion sensor at rest")}},
       {"NO_DATA", "LIMIT", "STOPPED", "INTERRUPTED"},
       Both({"Platine und Sensoren",
             "Der Mäher prüft, ob seine Platine antwortet, die Firmware passt und Sensoren, Regler und Akku Werte "
             "liefern. Dabei bewegt sich nichts.",
             "Schalte den Mäher ein, stell ihn frei hin, drücke keine Taste und versuche es dann erneut."},
            {"Board and sensors",
             "The mower checks that its board answers, the firmware fits and sensors, motor controllers and battery "
             "report. Nothing moves.",
             "Switch the mower on, let it stand free, press no button, then try again."})},
      {"input", "measure", true, true,
       "One input of hw/status by hand, part by part: each part of mode press, short or short_stops, see modes. With "
       "hw/inputs line by line: parts of one role need different lines, and every line of the role has to switch in "
       "the step. The program releases the emergency a part of mode press or short_stops brought by itself once the input "
       "is free, where the driver counts its latches and no other reason came up. Texts of the step by its role",
       {Word("role", "The input", Ids(SetupRoles()), true),
        Word("emergency", "The emergency a press brings; without, the one of the role", SetupEmergencies()),
        Seconds("within", 0.05, 10, 1, "The emergency follows the input within this time"),
        Seconds("time", 5, 300, 60, "Each part is done within this time"),
        Seconds("short_max", 0.1, 5, 0.5, "A part of mode short or short_stops switches for less than this"),
        Rounds(5)},
       {{"delay", "s",
         "From the input to the emergency, one value by part of mode press or short_stops with the id of the part"}},
       {"NOT_SEEN", "WRONG_INPUT", "NO_EMERGENCY", "STOPPED_EARLY", "LINE_SILENT", "NO_DATA", "STOPPED",
        "INTERRUPTED", "NOT_DONE", "NOT_OPENED"}},
      {"inputs_assign", "input", true, false,
       "Finds the line of every sensor, on a platform whose driver learns its inputs: the OS restarts with the driver "
       "watching its candidate lines (emergency INPUTS_LEARNING, nothing moves), watches them at rest for quiet, then "
       "takes one part after the other, each of a role (stop, lift, bumper_left or bumper_right) and with the delay_ms "
       "its line gets: one line alone changes, ask of the step names it, and setup.answer with accept yes takes it. "
       "After the last part the table goes into the settings the program writes for the platform, the OS restarts "
       "without learning and the step holds hw/inputs against the table. A board the learning driver held stays "
       "held after that restart (HIGH_LEVEL) until emergency.reset. setup.abort ends it with a restart as well. "
       "The steps input are open again after it. The step list names how the OS restarts (restart). Once the step "
       "is ok setup.answer takes delay_<part> for any of its parts, a whole number of ms from 0 to delay_ms of the "
       "part: the table is written with it, the OS restarts and the step holds hw/inputs against it again",
       {Word("node", "The node of the driver the table is written for", {}, true),
        Seconds("quiet", 3, 60, 10, "The lines are watched untouched for this time first"),
        Seconds("time", 5, 300, 60, "Each part is done within this time"),
        Seconds("restart_time", 20, 600, 120, "The OS is back within this time after a restart")},
       {{"line", "", "The line taken, one value by part with the id of the part"}},
       {"NO_LINE", "AMBIGUOUS", "FLUTTER", "NOT_APPLIED", "RESTART_FAILED", "NO_DATA", "STOPPED", "INTERRUPTED"},
       Both({"Eingänge zuordnen",
             "Der Mäher findet heraus, an welcher Leitung jeder Sensor hängt. Dafür startet MowBite OS neu; "
             "währenddessen stoppt kein Sensor, der Mäher fährt und mäht nicht.",
             "Löse jeden Sensor einzeln aus und lass die anderen in Ruhe."},
            {"Assign the inputs",
             "The mower finds the line every sensor is on. MowBite OS restarts for it; no sensor stops anything "
             "meanwhile, the mower does not drive or mow.",
             "Trigger every sensor on its own and leave the others alone."})},
      {"imu", "measure", true, true,
       "The mower is moved by hand, part by part, see moves: the IMU has to show each move with its sign",
       {Amount("tilt", "deg", 5, 25, 10, "How far a side goes up"),
        Amount("turn", "deg", 10, 90, 30, "How far the mower turns"),
        Seconds("time", 5, 300, 60, "Each part is done within this time")},
       {{"angle", "deg", "The angle reached, one value by part with the id of the part"}},
       {"NOT_SEEN", "WRONG_SIGN", "NO_EMERGENCY", "NO_DATA", "STOPPED", "INTERRUPTED", "NOT_DONE"},
       Both({"Lagesensor",
             "Kippe und drehe den Mäher von Hand, wie angezeigt. So zeigt sich, ob der Sensor richtig herum eingebaut "
             "ist. Löst dabei der Notaus aus, stelle den Mäher flach ab und warte: Nach etwa 3 Sekunden hebt er sich "
             "von selbst auf.",
             "Stimmt eine Richtung nicht, ist der Sensor anders eingebaut als eingestellt. Prüfe dann die Einbaulage "
             "in den Einstellungen der Plattform."},
            {"Motion sensor",
             "Tilt and turn the mower by hand as shown. This shows whether the sensor is mounted the right way "
             "round. If the emergency stop triggers, put the mower down level and wait: it releases itself after about "
             "3 seconds.",
             "If a direction is wrong, the sensor is mounted another way than set: check its mounting in the "
             "settings of the platform."})},
      {"position", "measure", true, true,
       "The position holds for time: solution, accuracy and rate of gps/quality, which needs no datum. Then the map "
       "takes the mean of the positions that held as the datum of the garden while it is empty and keeps a stored "
       "datum nearby",
       {Word("solution", "The solution it needs at least", {"fixed", "float"}, false, "fixed"),
        Amount("accuracy", "m", 0.005, 1, 0.05, "Accuracy at most"),
        Amount("rate", "Hz", 0.5, 20, 4, "Positions at least this often"),
        Seconds("time", 1, 60, 10, "How long all of it has to hold in a row"),
        Seconds("timeout", 10, 900, 180, "It gives up after this time")},
       {{"solution", "", "none, single, float or fixed", Named("Lösung", "Solution")},
        {"accuracy", "m", "Accuracy of the position", Named("Genauigkeit", "Accuracy")},
        {"rate", "Hz", "Rate of the positions", Named("Positionen je Sekunde", "Positions per second")}},
       {"NO_DATA", "NO_RTK", "LIMIT", "DATUM", "STOPPED", "INTERRUPTED"},
       Both({"Genaue Position",
             "Der Mäher wartet unter freiem Himmel auf eine genaue Position und hält sie einige Sekunden. Ist "
             "die Karte noch leer, wird diese Stelle der Bezugspunkt des Gartens.",
             "Sorge für freie Sicht zum Himmel, prüfe die Korrekturdaten und versuche es dann erneut."},
            {"Exact position",
             "The mower waits under the open sky for an exact position and holds it for some seconds. While the map "
             "is still empty, this spot becomes the reference point of the garden.",
             "Give it a free view of the sky and check the correction data, then try again."})},
      {"done_when", "confirm", false, true,
       "Done as soon as the OS sees its condition, see conditions; the app opens the screen open names, by default "
       "the one of the condition. Texts of the step by its condition",
       {Word("condition", "What it waits for", Ids(SetupConditions()), true)}},
      {"geometry", "input", false, true,
       "Done once every key of keys is confirmed in robot.geometry (robot.geometry.set with a value or with confirm); "
       "the app opens its screen of the dimensions. With at_platform done a key with the value of the platform counts "
       "as confirmed too, on a mower the platform knows (no choice of the mower, or one other than own). When the user "
       "picks own later, such a step opens again and the safety steps with it",
       {Words("keys", "Keys of x-geometry the user can set; none for all of them"),
        Word("at_platform", "done: a key with the value of the platform needs no word of the user", {"ask", "done"},
             false, "ask")},
       {},
       {},
       Both({"Maße prüfen",
             "Prüfe die Maße des Mähers auf der Zeichnung und bestätige oder ändere sie. Mit ihnen plant und fährt der "
             "Mäher.",
             "Miss nach und trage den Wert ein; alle Maße gelten ab der Mitte der Antriebsachse."},
            {"Check the dimensions",
             "Check the dimensions of the mower on the drawing and confirm or change them. The mower plans and "
             "drives with them.",
             "Measure again and enter the value; all dimensions count from the middle of the drive axle."}),
       "geometry"},
      {"wheels", "drive", true, false,
       "The mower propped up turns its wheels part by part, see wheel_parts: each part drives time s after a run-up of "
       "0.5 s, and the odometry has to show it with its sign and speed_min to speed_max times speed. In the part "
       "one_wheel only the right wheel turns, and inputs[] asks which one turns. " + DriveRules(),
       {Speed(), Seconds("time", 1, 3, 2, "Each part drives this long"),
        Amount("speed_min", "", 0.5, 1, 0.5, "The wheels turn at least this share of speed"),
        Amount("speed_max", "", 1, 1.5, 1.5, "The wheels turn at most this share of speed"), Rounds(5),
        Seconds("answer_time", 3, kSetupMoveTime, kSetupMoveTime,
                "The part one_wheel turns the wheel at most this long while it waits for the answer, then it stands "
                "and the answer is taken for " + Num(kSetupPressedTime) + " s more")},
       {{"speed", "m/s", "Speed of the wheels along the part, one value by part with the id of the part",
         Named("Geschwindigkeit", "Speed")}},
       DriveReasons({"WRONG_DIRECTION", "WRONG_WHEEL", "LIMIT", "NOT_SEEN", "NOT_DONE"}),
       Both({"Räder", "Den Mäher hinten aufbocken. Die Vorderräder bleiben am Boden. Sichere sie gegen Wegrollen, der "
                      "Bock darf nicht rutschen. Der Mäher dreht seine Räder langsam vor, zurück und zu beiden Seiten. "
                      "Zum Schluss dreht nur ein Rad: Gib an, welches.",
             "Dreht ein Rad falsch herum oder das falsche, prüfe die Anschlüsse der Motoren und die Einstellungen der "
             "Plattform."},
            {"Wheels", "Prop up the rear of the mower. Keep the front wheels on the ground. Block them so they can't "
                       "roll, and make sure the stand can't slip. The mower turns its wheels slowly forwards, "
                       "backwards and to both sides. At the end only one wheel turns: tell which one.",
             "If a wheel turns the wrong way or the wrong one turns, check the plugs of the motors and the settings of "
             "the platform."})},
      {"stop_moving", "drive", true, false,
       "While the wheels turn, the user triggers the input of a part (role as in a step input): the wheels stand "
       "within stop_max, the emergency of the role follows, nothing starts again for hold s, the program releases the "
       "emergency itself as in a step input, nothing starts for hold s, and a new command turns the wheels again. "
       + DriveRules(),
       {Speed(), Seconds("time", 3, kSetupMoveTime, 8, "The wheels turn at most this long for the action of a part"),
        StopMax(), Hold(), Rounds(5)},
       {{"stand", "s", "From the input to standing wheels, one value by part with the id of the part",
         Named("Standzeit", "Time to stand")}},
       DriveReasons({"NOT_SEEN", "LIMIT", "STARTED_AGAIN", "NO_EMERGENCY", "NOT_RELEASED", "NO_RESTART", "NOT_DONE"}),
       Both({"Stopp bei drehenden Rädern",
             "Die Räder drehen langsam, der Mäher ist aufgebockt. Löse den angezeigten Sensor aus: Die Räder müssen "
             "sofort stehen und stehen bleiben.",
             "Bleiben die Räder nicht stehen, lass den Mäher nicht fahren und prüfe Sensor, Kabel und Platine."},
            {"Stop with turning wheels",
             "The wheels turn slowly with the mower propped up. Trigger the sensor shown: the wheels have to stand at "
             "once and stay so.",
             "If the wheels do not stand, don't let the mower drive; check sensor, cable and board."})},
      {"no_command", "drive", true, false,
       "While the wheels turn, the program sends no commands any more: the wheels stand within stop_max of the last "
       "one by the watchdogs alone and do not start for hold s; then a new command turns them again. No emergency. "
       + DriveRules(),
       {Speed(), StopMax(), Hold(), Rounds(5)},
       {{"stand", "s", "From the last command to standing wheels, one value by round",
         Named("Standzeit", "Time to stand")}},
       DriveReasons({"LIMIT", "STARTED_AGAIN", "NO_RESTART"}),
       Both({"Stopp ohne Fahrbefehl",
             "Die Räder drehen langsam, dann kommen keine Fahrbefehle mehr. Die Räder müssen von selbst stehen "
             "bleiben. Kurz danach laufen sie von selbst wieder an. Das gehört zum Test und kann sich mehrmals "
             "wiederholen. Fass die Räder erst an, wenn der Schritt beendet ist.",
             "Drehen die Räder weiter, lass den Mäher nicht fahren und prüfe die Wächter der Plattform."},
            {"Stop without commands",
             "The wheels turn slowly, then the drive commands stop. The wheels must stop on their own. Shortly after, "
             "they start turning again on their own. This is part of the test and may repeat several times. Don't "
             "touch the wheels until the step is finished.",
             "If the wheels keep turning, don't let the mower drive; check the watchdogs of the platform."})},
      {"silence", "drive", true, false,
       "Round by round, while the wheels turn: hw/silence for silence_max_s of the driver, commands go on. The board "
       "stops the wheels by itself within stop_max of the answer, nothing starts until hold s after the silence; then "
       "the driver shows emergencies of the list and LATCH only, the program releases them itself, nothing starts for "
       "hold s and a new command turns the wheels. The stand times of the rounds differ by spread_max at most. "
       "Offered where hw/capabilities has silence_max_s. With last_setpoint yes the last frame before each silence is "
       "a setpoint and the silence lasts silence_last_setpoint_max_s: the board stops by its own limit within stop_max "
       "(offered where hw/capabilities has it). " + DriveRules(),
       {Speed(), StopMax(6), Hold(), Amount("rounds", "", 1, 10, 5, "How many rounds"),
        Seconds("spread_max", 0.05, 1, 0.3, "Stand times of the rounds differ this much at most"), Emergencies(),
        Word("last_setpoint", "yes: the board keeps the last setpoint until its own limit", {"yes", "no"}, false,
             "no")},
       {{"stand", "s", "From the answer of hw/silence to standing wheels, one value by round, round_1 and on",
         Named("Runde", "Round")},
        {"spread", "s", "Longest less shortest stand of the rounds", Named("Streuung", "Spread")}},
       DriveReasons({"DRIVER_REFUSED", "LIMIT", "STARTED_AGAIN", "NO_EMERGENCY", "NOT_RELEASED", "NO_RESTART"}),
       Both({"Stopp ohne Steuerung",
             "Die Räder drehen langsam, dann schweigt die Steuerung einige Sekunden, mehrmals hintereinander. Die "
             "Platine muss die Räder jedes Mal von selbst anhalten. Dazwischen laufen sie von selbst wieder an. Das "
             "gehört zum Test. Fass die Räder erst an, wenn der Schritt beendet ist.",
             "Hält die Platine nicht an, lass den Mäher nicht fahren und prüfe die Einstellungen der Platine."},
            {"Stop without controller",
             "The wheels turn slowly, then the controller goes silent for a few seconds, several times in a row. The "
             "board must stop the wheels on its own each time. In between, they start turning again on their own. "
             "This is part of the test. Don't touch the wheels until the step is finished.",
             "If the board does not stop, don't let the mower drive; check the settings of the board."})},
      {"driver_end", "drive", true, false,
       "While the wheels turn: hw/end, commands go on. The driver is back within return_max (hw/status fresh after a "
       "gap), the wheels stand and do not start for hold s, the driver shows emergencies of the list and LATCH only, "
       "the program releases them itself, nothing starts for hold s and a new command turns the wheels. Offered where "
       "hw/capabilities has driver_end and the launch has at least two restarts of the driver left. " + DriveRules(),
       {Speed(), Hold(), Seconds("return_max", 5, 60, 20, "The driver is back within this time"), Emergencies(),
        Rounds(2)},
       {{"return", "s", "From the answer of hw/end to the first hw/status of the new driver",
         Named("Treiber zurück nach", "Driver back after")}},
       DriveReasons({"DRIVER_REFUSED", "NO_RETURN", "STARTED_AGAIN", "NO_EMERGENCY", "NOT_RELEASED", "NO_RESTART"}),
       Both({"Stopp bei Treiberende",
             "Die Räder drehen langsam, dann beendet sich der Treiber der Platine und startet neu. Die Räder müssen "
             "anhalten und gesperrt bleiben, bis das Programm sie freigibt. Danach laufen sie von selbst wieder an. "
             "Das gehört zum Test und kann sich wiederholen. Fass die Räder erst an, wenn der Schritt beendet ist.",
             "Bleiben die Räder nicht stehen oder kommt der Treiber nicht zurück, lass den Mäher nicht fahren und "
             "starte MowBite OS neu."},
            {"Stop when the driver ends",
             "The wheels turn slowly, then the board's driver shuts down and restarts. The wheels must stop and stay "
             "locked until the program releases them. After that, they start turning again on their own. This is part "
             "of the test and may repeat. Don't touch the wheels until the step is finished.",
             "If the wheels do not stand or the driver does not come back, don't let the mower drive and restart "
             "MowBite OS."})},
      {"ground", "drive", true, false,
       "On the ground, the parts of ground_parts in one run. straight: about distance m forwards at speed, then the "
       "program sends nothing: the mower stands within quiet_max s and goes quiet_way m at most after the last "
       "command, and the way by odometry and by gps/absolute_pose differ by the share ratio at most. turn: angle deg "
       "to the left on the spot at turn_rate, then back to the right: the IMU turns with the sign of each command and "
       "by the odometry within the share ratio. stop: back towards the start at speed, at most as far as straight "
       "went, until the user presses STOP: the mower stands within stop_max s and goes stop_way m at most after the "
       "press, the emergency follows, nothing starts for hold s, the program releases it itself and nothing starts "
       "for hold s. bumper: at bumper_speed in bumper_direction against a heavy, padded obstacle, the same as "
       "stop for the bumper. No new command after a stop on the ground. A stop or bumper the step saw nothing of "
       "within time asks pressed. Needs an RTK fix (NO_RTK) and, while the lock is closed, every other safety step of "
       "the list passed (SAFETY_AIR). Not propped up: mowbite_safety holds it to its bounds on the ground, without "
       "pose and fence. " + DriveRules(),
       {Amount("speed", "m/s", 0.05, kSetupGroundSpeed, kSetupGroundSpeed, "Speed of straight and stop"),
        Amount("distance", "m", 1, 2.5, 2, "How far straight goes before the program falls silent"),
        Amount("turn_rate", "rad/s", 0.25, kSetupGroundTurn, 0.3, "Turn rate of turn"),
        Amount("angle", "deg", 45, 120, 90, "How far turn goes to each side"),
        Amount("ratio", "", 0.05, 0.5, 0.2,
               "Share by which the way by GNSS may differ from the odometry, and the turn of the IMU from it"),
        Amount("bumper_speed", "m/s", 0.03, 0.1, 0.1, "Speed of bumper"),
        Word("bumper_direction", "The way bumper drives: where the bumper is", {"forward", "backward"}, false,
             "forward"),
        Seconds("time", 3, kSetupMoveTime, 8, "stop and bumper drive at most this long for the action"),
        StandTime("quiet_max", 1, "straight: the mower stands within this time of the last command"),
        StandWay("quiet_way", 0.6, "straight: the mower goes at most this far after the last command"),
        StandTime("stop_max", 0.5, "stop and bumper: the mower stands within this time of the trigger"),
        StandWay("stop_way", 0.3, "stop and bumper: the mower goes at most this far after the trigger"), Hold()},
       {{"stand", "s", "From the last command (straight) or the trigger to standing wheels, by part: <part>_stand",
         Named("Standzeit", "Time to stand")},
        {"way", "m", "The way by odometry from the last command or the trigger until the wheels stand, by part: "
                     "<part>_way",
         Named("Weg bis zum Stand", "Way until standing")},
        {"gnss", "", "straight: the way by GNSS divided by the way by odometry", Named("Weg nach GPS", "Way by GPS")},
        {"turn", "", "turn: the turn of the IMU divided by the one of the odometry, by side: turn_left, turn_right",
         Named("Drehung Lagesensor", "Turn of the motion sensor")}},
       DriveReasons({"WRONG_DIRECTION", "LIMIT", "NO_STANDSTILL", "STARTED_AGAIN", "NO_EMERGENCY", "NOT_RELEASED",
                     "NOT_SEEN", "NOT_DONE", "NO_RTK"}),
       Both({"Fahren am Boden",
             "Der Mäher fährt etwa 2 m geradeaus und bleibt von selbst stehen, dreht sich nach links und zurück, fährt "
             "zurück, bis du STOP drückst, und zum Schluss langsam gegen etwas Schweres mit Polster.",
             "Bleibt der Mäher nicht rechtzeitig stehen, lass ihn nicht mähen. Die Werte zeigen, wo es hakt; prüfe "
             "Räder, Bremsweg und Platine. Weicht nur die Drehung ab, rutschen meist die Räder. Wiederhole den Schritt "
             "dann auf festem Boden oder trockenem, kurzem Rasen."},
            {"Driving on the ground",
             "The mower drives about 2 m straight on and stops by itself, turns to the left and back, drives back "
             "until you press STOP, and at the end slowly against something heavy and padded.",
             "If the mower does not stop in time, don't let it mow. The values show where it fails; check wheels, "
             "braking distance and board. If only the turn differs, the wheels mostly slip: repeat on firm ground "
             "or dry, short grass."})},
      {"blade", "blade", true, false,
       "The parts of blade_parts in one run (a list may leave out bumper alone), the blade taken off and the wheels "
       "without a command. Where "
       "hw/capabilities has blade_allowed false, setup.start writes allow_blade for node into the parameter file of "
       "the program and restarts the OS (restart of the step): after it a second setup.start runs the step, never "
       "the restart itself; a blade the driver still does not allow blocks with BLADE_NOT_ALLOWED. Each part starts "
       "the blade at percent and height through the logic (setup/motion blade) until it turns at rpm within spin_up "
       "s. on_off: off, it stands (below still_rpm) within off_max s. lease: one request on lease s that is not "
       "renewed, the driver switches it off: it stands within lease plus lease_extra s of that request. silent: "
       "hw/silence with blade: the board stops it within silent_max s of the answer, then the driver shows "
       "emergencies of the list and LATCH only and the program releases them itself. stop, lift and bumper: the user "
       "triggers the input of the role within time s: it stands within stop_max s of the input, the emergency of the "
       "role follows and the program releases it itself. After every stand nothing turns for hold s, after a release "
       "again. A part the step saw nothing of within time asks pressed. Needs the inputs checked standing "
       "(SAFETY_INPUTS) and a driver that offers hw/silence; the mower is in IDLE off the charging contacts, without "
       "emergency or hold, in the sub state SETUP meanwhile, the blade turns only there and goes off when it ends. "
       "setup.start confirms blade_removed and hand_at_stop; setup.keep at least every " +
           Num(kSetupKeepTimeout) + " s from the client that started it keeps it going (else RELEASED). After a press "
           "nothing turns until the answer yes to go_on of that client; any other may answer no.",
       {Word("node", "The node of the driver allow_blade is written for", {}, true),
        Amount("percent", "%", 1, 100, 100, "Speed of the blade in percent of the driver"),
        Amount("height", "mm", 0, 120, 0, "Cutting height while it turns, 0 for the default of the driver"),
        Amount("rpm", "rpm", 100, 10000, 2000, "The blade counts as turning from this speed on"),
        Seconds("spin_up", 1, 10, 3, "The blade turns at rpm within this time of the request"),
        Amount("still_rpm", "rpm", 10, 1000, 100, "Below this speed the blade stands"),
        Seconds("off_max", 0.2, 6, 1, "on_off: the blade stands within this time of the off"),
        Seconds("lease", 0.5, 5, 1, "Lease of the requests of the step, at most blade_lease_max_s of the driver"),
        Seconds("lease_extra", 0.2, 6, 1, "lease: the blade stands within lease and this time of the request"),
        Seconds("silent_max", 0.2, 6, 1, "silent: the blade stands within this time of the answer of hw/silence"),
        Seconds("stop_max", 0.2, 6, 1, "stop, lift and bumper: the blade stands within this time of the input"),
        Seconds("time", 3, kSetupMoveTime, 8, "stop, lift and bumper: the blade turns at most this long for the "
                                               "action"),
        Seconds("hold", 0.5, 5, 1, "The blade does not turn for this time, after it stood and after the release"),
        Emergencies(), Rounds(5)},
       {{"rpm", "rpm", "on_off: the speed the blade reached", Named("Drehzahl", "Speed")},
        {"stand", "s", "From the off, the request not renewed, the answer of hw/silence or the input to the standing "
                       "blade, by part with the id of the part",
         Named("Standzeit", "Time to stand")}},
       {"NO_START", "LIMIT", "STARTED_AGAIN", "NO_EMERGENCY", "NOT_RELEASED", "DRIVER_REFUSED", "NOT_SEEN",
        "NOT_DONE", "LOGIC_REFUSED", "RELEASED", "EMERGENCY", "NO_DATA", "STOPPED", "INTERRUPTED"},
       Both({"Messer",
             "Die Messerscheibe ist ab. Der Motor läuft mehrmals an und wird auf verschiedene Weise gestoppt: durch "
             "Abschalten, ohne Verlängerung, ohne Steuerung und zum Schluss von dir, wie angezeigt. Er muss "
             "jedes Mal rechtzeitig stehen. Nach den automatischen Stopps läuft er von selbst wieder an. Das gehört "
             "zum Test. Nur wenn du ihn selbst gestoppt hast, wartet er, bis du auf „Weiter“ tippst. Fass den Motor "
             "erst an, wenn der Schritt beendet ist.",
             "Steht der Motor nicht rechtzeitig oder läuft er unerwartet wieder an, lass den Mäher nicht mähen und "
             "prüfe Platine und Motor."},
            {"Blade",
             "The blade disc is off. The motor starts several times and is stopped in different ways: by switching it "
             "off, when the timer expires, when the controller goes silent, and at the end by you, as shown. "
             "It must stop in time each time. After the automatic stops, it starts again "
             "on its own. This is part of the test. If you stopped it yourself, it waits until you tap \"Go on\". "
             "Don't touch the motor until the step is finished.",
             "If the motor doesn't stop in time or starts again unexpectedly, don't let it mow. Check the board and "
             "motor."})},
      {"link", "measure", true, true,
       "Only with firmware: the link to the board at rest for time, nothing to be touched: frames per second of each "
       "module of fast within fast_min and fast_max, of medium at least medium_min, of slow at least slow_min (from "
       "hw/link_stats), frames with a wrong checksum at most checksum_max and of a wrong length at most length_max, no "
       "input switched and no emergency. Frames of unknown modules are counted, not judged. The step firmware holds "
       "the whole measurement to the same bounds and to no unknown module this step did not see",
       {Seconds("time", 10, 300, 60, "How long it watches"),
        Words("fast", "Modules of hw/link_stats that come often"),
        Amount("fast_min", "Hz", 1, 1000, 80, "Frames of each of fast per second at least"),
        Amount("fast_max", "Hz", 1, 1000, 120, "Frames of each of fast per second at most"),
        Words("medium", "Modules that come a few times a second"),
        Amount("medium_min", "Hz", 0.1, 100, 2, "Frames of each of medium per second at least"),
        Words("slow", "Modules that come about once a second"),
        Amount("slow_min", "Hz", 0.1, 100, 1, "Frames of each of slow per second at least"),
        Amount("checksum_max", "", 0, 100, 0, "Frames with a wrong checksum at most"),
        Amount("length_max", "", 0, 100, 0, "Frames of a known module with a wrong length at most")},
       {{"rate", "Hz", "Frames per second of a module, one value by module with its name",
         Named("Meldungen je Sekunde", "Frames per second")},
        {"checksum_errors", "", "Frames with a wrong checksum", Named("Prüfsummenfehler", "Checksum errors")},
        {"length_errors", "", "Frames of a known module with a wrong length", Named("Längenfehler", "Length errors")},
        {"unknown_frames", "", "Frames of modules the driver does not know", Named("Unbekannte Meldungen",
                                                                                    "Unknown frames")},
        {"inputs", "", "Inputs that switched, none for ok", Named("Eingänge in Ruhe", "Inputs at rest")}},
       {"LIMIT", "WRONG_INPUT", "EMERGENCY", "NO_DATA", "NOT_OPENED", "STOPPED", "INTERRUPTED"},
       Both({"Verbindung zur Platine",
             "Der Mäher zählt eine Minute lang die Meldungen seiner Platine und ihre Fehler. Berühre dabei nichts.",
             "Kommen Fehler oder zu wenige Meldungen, prüfe Kabel und Stecker zur Platine und versuche es dann "
             "erneut."},
            {"Link to the board",
             "For a minute the mower counts the frames of its board and their errors. Touch nothing meanwhile.",
             "If errors come or too few frames: check cable and plugs to the board, then try again."})},
      {"latch", "measure", true, true,
       "Only with firmware: how the board holds its inputs, part by part (role, mode). The program sends a clear of "
       "the board only through setup/firmware_measure. short of stop: pressed and let go, stop stays at least hold_min "
       "and one clear ends it within clear_max. short of a bumper side: pressed and let go, it ends without a clear "
       "within fall_max of switching (later is NOT_DONE, still on after time LIMIT). press: held, clears every "
       "clear_every, clears times, the input stays each time. release: after the input of "
       "the part before is let go (the mower put down), settle s later one clear ends it within clear_max. Every "
       "deviation fails it; an input that stays after the clear of short or release ends it open (NOT_DONE)",
       {Seconds("time", 5, 120, 30, "Each part is done within this time"),
        Seconds("hold_min", 1, 10, 3, "short of stop: the input stays at least this long without a clear"),
        Seconds("clear_max", 0.05, 2, 0.2, "A clear ends the input within this time of the clear going out"),
        Seconds("clear_every", 0.2, 5, 0.5, "press: one clear this often"),
        Amount("clears", "", 1, 10, 4, "press: how many clears"),
        Seconds("settle", 0.5, 10, 2, "release: the clear comes this long after the part began"),
        Seconds("fall_max", 0.2, 5, 1, "short of a bumper side: the input falls within this time of switching"),
        Rounds(5, 2)},
       {{"held", "s", "short: how long the input stood before the clear or before it fell, one value by part"},
        {"cleared", "s", "From the clear going out to the input ending, one value by part of short or release"}},
       {"LIMIT", "WRONG_INPUT", "NOT_DONE", "NO_DATA", "NOT_OPENED", "EMERGENCY", "STOPPED", "INTERRUPTED"},
       Both({"Halten der Eingänge",
             "Der Mäher prüft, wie seine Platine STOP, Stoßfänger und Anheben festhält und wieder freigibt. Folge den "
             "Anweisungen genau.",
             "Weicht ein Wert ab, verhält sich diese Firmware anders als die bekannte. Gib sie dann nicht frei."},
            {"Holding of the inputs",
             "The mower checks how its board holds STOP, bumper and lifting and lets them go again. Follow the "
             "instructions closely.",
             "If a value differs, this firmware behaves otherwise than the known one: don't release it."})},
      {"firmware", "confirm", true, false,
       "Only with firmware, last of the stage: once every other step with firmware passed in this run, it holds the "
       "whole run to the bounds of the step link, then counts the run as passed. After a run that failed for real two "
       "runs in a row have to pass. Then, for firmware hw/capabilities names with firmware_source none, it writes "
       "the versions of boards in their order and the device_hash, joined by / (\"<version>/<version>/<device_hash>\"), "
       "into measured_firmware for node (parameter file of the program) and restarts "
       "the OS: after it hw/capabilities has to show firmware_source measured. With firmware_measure_force of the "
       "setup program and firmware listed it writes nothing. A run that fails for real takes the entry out again; "
       "setup.reset and setup.platform.set take it out with every count",
       {Word("node", "The node of the driver measured_firmware is written for", {}, true),
        Words("boards", "The boards of firmware in hw/capabilities the entry names, in its order; others do not count",
              {}, true),
        Seconds("restart_time", 20, 600, 120, "The OS is back within this time after the restart")},
       {{"runs", "", "Runs passed in a row, of needed", Named("Bestandene Läufe", "Runs passed")},
        {"rate", "Hz", "Frames per second of a module over the whole run, one value by module with its name",
         Named("Meldungen je Sekunde", "Frames per second")},
        {"checksum_errors", "", "Frames with a wrong checksum in the whole run", Named("Prüfsummenfehler",
                                                                                       "Checksum errors")},
        {"length_errors", "", "Frames of a wrong length in the whole run", Named("Längenfehler", "Length errors")},
        {"written", "", "The entry of measured_firmware written, empty for none", Named("Freigabe", "Release")}},
       {"LIMIT", "RUN_AGAIN", "FIRMWARE_CHANGED", "NOT_APPLIED", "RESTART_FAILED", "NO_DATA", "STOPPED",
        "INTERRUPTED"},
       Both({"Firmware freigeben",
             "Sind alle Messungen bestanden, gibt der Mäher genau diese Firmware auf genau diesem Gerät frei. Die "
             "Messung lässt sich als Datei teilen.",
             "Fehlt ein Lauf, wiederhole die Messung von vorn."},
            {"Release the firmware",
             "Once every measurement passed, the mower releases exactly this firmware on exactly this device. The "
             "measurement can be shared as a file.",
             "If a run is missing, repeat the measurement from the start."})},
      {"summary", "confirm", true, false,
       "Opens the lock of autonomous driving and mowing with one tap: blocked while a safety step of the list is not "
       "ok (SAFETY_STEPS, skipped ones named apart) or the clock is not safe (CLOCK_UNSAFE). setup.start confirms "
       "seen_myself, writes into the parameter file of the program for node the date of today (UTC) as " +
           std::string(kSafetyDate) + " and the longest stand time of the step silence as " + kFailsafeWithoutHost +
           ", and restarts the OS (restart of the step list). After the restart every board has to name its firmware "
           "(the result of the step holds it, other_firmware of safety compares it) and hw/capabilities has to show "
           "the date "
           "written, or a date the file kept by hand sets, and the stand time unless that file sets it: then the step "
           "is ok, a reset of the lock goes and the lock opens (SETUP safety_opened). Else NOT_APPLIED, naming the "
           "setting of the file kept by hand. Until it passes, a date the program wrote does not open the lock. A "
           "safety step that fails later makes it open again; the lock itself only closes for that step",
       {Word("node", "The node of the driver the date and the stand time are written for", {}, true),
        Seconds("restart_time", 20, 600, 120, "The OS is back within this time after the restart")},
       {{"date", "", "The date written, YYYY-MM-DD", Named("Datum", "Date")},
        {"failsafe", "s", "The stand time written: the longest of the step silence",
         Named("Stopp ohne Steuerung", "Stop without controller")}},
       {"NOT_APPLIED", "RESTART_FAILED", "NO_DATA", "STOPPED", "INTERRUPTED"},
       Both({"Sicherheit freigeben",
             "Sind alle Sicherheitsprüfungen bestanden, gibt der Mäher mit einem Tipp das selbstständige Fahren und "
             "Mähen frei. Dafür startet MowBite OS einmal neu.",
             "Fehlt eine Prüfung, schließe sie zuerst ab. Erscheint der Haken nach dem Neustart nicht, prüfe die von "
             "Hand gepflegte Gerätedatei."},
            {"Release safety",
             "Once every safety check passed, one tap lets the mower drive and mow on its own. MowBite OS restarts "
             "once for it.",
             "If a check is missing, finish it first. If the checkmark does not appear after the restart, check the "
             "device file kept by hand."})},
      {"hardware", "confirm", true, false,
       "Switches the drivers of the platform on, which an installation leaves off (MOWBITE_HARDWARE=false): ok while "
       "they run. setup.start asks mowbite-host for host.hardware on, which writes it into the settings of the OS "
       "and restarts it; after the restart the drivers have to run, else NOT_APPLIED. Only with restart host in the "
       "step list and in IDLE. Without a safety measurement only the remote control drives and the blade stays "
       "locked, as with every driver",
       {Seconds("restart_time", 20, 600, 120, "The OS is back within this time after the restart")},
       {},
       {"NOT_APPLIED", "RESTART_FAILED", "STOPPED", "INTERRUPTED"},
       Both({"Hardware einschalten",
             "Nach der Installation spricht MowBite OS die Platine noch nicht an. Mit einem Tipp startet es neu und "
             "schaltet die Treiber ein. Dabei bewegt sich nichts.",
             "Erscheint der Haken nach dem Neustart nicht, schalte den Mäher aus und wieder ein und wiederhole den "
             "Schritt."},
            {"Switch the hardware on",
             "After the installation MowBite OS does not talk to the board yet. One tap restarts it with the drivers "
             "on. Nothing moves.",
             "If the checkmark does not appear after the restart: switch the mower off and on again and repeat the "
             "step."})},
      {"platform", "platform", false, true,
       "Which mower this is: ok while the OS runs as one, the only step while none is chosen (robot_state SETUP with "
       "sub_state PLATFORM, no driver, no port open). setup.platforms lists the mowers of the image, "
       "setup.platform.set chooses one and restarts the OS as it; the step board then shows whether the board "
       "answers as that mower's. Another choice later takes every result back and closes the lock with a reset",
       {}, {}, {},
       Both({"Mäher wählen",
             "MowBite OS muss wissen, welcher Mäher das ist. Erst danach spricht es seine Platine an.",
             "Wähle den Mäher aus der Liste. Antwortet die Platine danach nicht, wähle einen anderen."},
            {"Choose the mower",
             "MowBite OS has to know which mower this is. Only then does it talk to its board.",
             "Pick the mower from the list. Should the board not answer after it, pick another one."})},
  });
  return checks;
}

bool SetupClosesLock(const std::string& check, const std::string& reason) {
  return SafetyChecks().count(check) > 0 && ClosingReasons().count(reason) > 0;
}

const SetupCheck* FindSetupCheck(const std::string& name) {
  for (const auto& check : SetupChecks()) {
    if (check.name == name) return &check;
  }
  return nullptr;
}

Json SetupCatalog() {
  const auto named = [](const auto& names) {
    Json out = Json::object();
    int order = 0;
    for (const SetupName& name : names) {
      Json entry = {{"order", order++}, {"description", name.text}};
      if (!name.texts.empty()) entry["texts"] = Texts(name.texts);
      out[name.id] = entry;
    }
    return out;
  };
  Json roles = named(SetupRoles());
  for (const auto& role : SetupRoles()) {
    roles[role.id]["group"] = role.group;
    roles[role.id]["emergency"] = role.emergency;
  }
  Json conditions = named(SetupConditions());
  for (const auto& condition : SetupConditions()) conditions[condition.id]["open"] = condition.open;
  Json accept = {{"description", SetupAccept().text},
                 {"texts", Texts(SetupAccept().texts)},
                 {"values", named(SetupAcceptValues())}};
  Json wheel = {{"description", SetupWheelQuestion().text},
                {"texts", Texts(SetupWheelQuestion().texts)},
                {"values", named(SetupWheelValues())}};
  Json pressed = {{"description", SetupPressed().text},
                  {"texts", Texts(SetupPressed().texts)},
                  {"values", named(SetupPressedValues())},
                  {"time", kSetupPressedTime}};
  Json go_on = {{"description", SetupGoOn().text},
                {"texts", Texts(SetupGoOn().texts)},
                {"last", {{"description", SetupGoOnLast().text}, {"texts", Texts(SetupGoOnLast().texts)}}},
                {"values", named(SetupGoOnValues())},
                {"time", kSetupPressedTime}};
  Json delay = {{"description", SetupDelay().text},
                {"texts", Texts(SetupDelay().texts)},
                {"prefix", kSetupDelayPrefix},
                {"unit", "ms"}};
  Json driving = Json::object();
  for (const auto& value : SetupDrivingValues()) {
    driving[value.id] = {{"description", value.text}, {"node", value.node}, {"key", value.key},
                         {"unit", value.unit},        {"min", value.min},   {"max", value.max},
                         {"texts", Texts(value.texts)}};
    if (!value.below_key.empty()) driving[value.id]["along"] = {{"key", value.below_key}, {"below", value.below}};
  }
  Json checks = Json::object();
  for (const auto& check : SetupChecks()) {
    Json params = Json::object();
    for (const auto& param : check.params) {
      Json entry = {{"description", param.text}, {"required", param.required}};
      if (param.type == Type::kNumber) {
        entry["type"] = "number";
        entry["unit"] = param.unit;
        entry["min"] = param.min;
        entry["max"] = param.max;
        if (!param.required) entry["default"] = param.def;
      } else {
        entry["type"] = param.type == Type::kArray ? "list" : "text";
        if (!param.values.empty()) entry["values"] = param.values;
        if (!param.word.empty()) entry["default"] = param.word;
      }
      params[param.name] = entry;
    }
    Json values = Json::object();
    for (const auto& value : check.values) {
      Json entry = {{"unit", value.unit}, {"description", value.text}};
      if (!value.texts.empty()) entry["texts"] = Texts(value.texts);
      values[value.id] = entry;
    }
    Json entry = {{"kind", check.kind},        {"start", check.start}, {"auto", check.automatic},
                  {"description", check.text}, {"params", params},     {"values", values},
                  {"reasons", check.reasons},  {"safety", check.safety}};
    if (!check.texts.empty()) entry["texts"] = Texts(check.texts);
    if (!check.open.empty()) entry["open"] = check.open;
    checks[check.name] = entry;
  }
  return {{"description",
           "The setup program: stages in their order, the checks a step of setup/setup.yaml of a platform can be "
           "(kind, whether setup.start begins it, params with the bounds and defaults of the code, values, reasons of "
           "SETUP_STEP, the screen it opens), roles of the inputs (group, emergency of a press; a role is named as its "
           "flag in hw/status) and modes of a part, moves of a step imu, conditions of a step done_when with their "
           "screen, points to confirm, reasons to skip, the question of a step inputs_assign and the delays it takes "
           "once it is ok, the values of a step driving_values (along: a second parameter that goes along, below "
           "less), the ways to restart, the parts of a step wheels and its question, the parts of the steps "
           "ground and blade, the question pressed of a safety step that saw nothing (a check with safety closes the lock when "
           "it fails with a reason that has closes in x-reasons of SETUP_STEP), the question go_on after an emergency "
           "of a press that a step released itself, and the limits; texts by language "
           "where the OS has them. The steps themselves come with setup.get"},
          {"stages", named(SetupStages())},
          {"checks", checks},
          {"roles", roles},
          {"modes", named(SetupModes())},
          {"moves", named(SetupMoves())},
          {"conditions", conditions},
          {"points", named(SetupPoints())},
          {"skip_reasons", named(SetupSkipReasons())},
          {"accept", accept},
          {"delay", delay},
          {"driving_values", driving},
          {"restart", named(SetupRestarts())},
          {"wheel_parts", named(SetupWheelParts())},
          {"ground_parts", named(SetupGroundParts())},
          {"blade_parts", named(SetupBladeParts())},
          {"wheel", wheel},
          {"pressed", pressed},
          {"go_on", go_on},
          {"open", SetupOpens()},
          {"symbols", SetupSymbols()},
          {"states", SetupStates()},
          {"limits",
           {{"steps", kSetupMaxSteps},
            {"parts", kSetupMaxParts},
            {"image_bytes", kSetupImageBytes},
            {"skip_text", kSetupMaxSkipText},
            {"shape_parts", kShapeMaxParts},
            {"shape_part_points", kShapeMaxPartPoints},
            {"shape_points", kShapeMaxPoints},
            {"raised_speed", kSetupRaisedSpeed},
            {"raised_turn", kSetupRaisedTurn},
            {"ground_speed", kSetupGroundSpeed},
            {"ground_turn", kSetupGroundTurn},
            {"move_time", kSetupMoveTime},
            {"keep", kSetupKeepTimeout},
            {"closed", kSetupMaxClosed}}},
          {"shape_kinds", ShapeKinds()}};
}

namespace {

Field Closed() {
  Field closed = Rows("closed", "What keeps the lock closed: a failed safety step until it passes again, or a reset",
                      {Nullable(Text("step", "The step, null for a reset")), Nullable(Text("part", "The part")),
                       Text("reason", "A reason of SETUP_STEP, or for a reset RESET or UNREADABLE"),
                       Number("t", "unix s", "When")});
  closed.max = kSetupMaxClosed;
  return closed;
}

}  // namespace

Field SetupImage(std::string text) {
  return Object("image", std::move(text),
                {Text("name", "Its name for setup.image"), Text("sha256", "sha256 of the file, to keep it by"),
                 Integer("bytes", "Its size"), Text("type", "Always image/svg+xml")});
}

Field SetupState() {
  Field image_fields = SetupImage("The image of the step, null for none: the app draws symbol then");
  image_fields.fields.push_back(
      Nullable(Object("accent", "A second image of the same size to lay over it, for the spot to press; null for none",
                      {Text("name", "Its name for setup.image"), Text("sha256", "sha256 of the file"),
                       Integer("bytes", "Its size")})));
  const Field step = Rows(
      "steps", "The steps in the order of the step list",
      {Text("id", "Name of the step in setup.*"),
       Text("stage", "Its stage"),
       Text("check", "Its check, a key of x-setup.checks"),
       Text("kind", "How to show it: confirm, input, measure, drive, blade or platform (the choice of the mower, "
                    "setup.platforms and setup.platform.set); a kind the app does not know as text with a button"),
       Text("state", "locked: a step of needs is not ok; open; running; ok; failed; skipped; stale", true,
            SetupStates()),
       Bool("safety", "A safety step: failing it with a reason that closes closes the lock, passing it opens it again"),
       Bool("firmware", "A step of the owner measurement of firmware: it never touches the lock, its runs count in "
                        "firmware of the state"),
       Integer("attempt", "How often it was started or answered"),
       List("needs", "Steps that have to be ok before this one", Type::kString),
       Open(Rows("blocked",
                 "What keeps it from going on right now, reasons of SETUP_BLOCKED in x-reasons with their fields",
                 {Text("reason", "A fixed name in capitals"), Text("message", "English text")})),
       Nullable(Object("motion", "What moves in the step, null for nothing",
                       {Bool("wheels", "The program turns the wheels"), Bool("blade", "The program turns the blade"),
                        Bool("raised", "The mower is propped up"),
                        Number("max_speed", "m/s", "The fastest a wheel turns"),
                        Nullable(Number("max_distance", "m", "The longest way on the ground, null while propped up")),
                        Number("max_time", "s", "The longest single move")})),
       Rows("confirm", "Points setup.start has to name in confirm", {Text("id", "Name of the point"), TextsField()}),
       Bool("start", "setup.start begins it"),
       Bool("auto", "Its ticks come without a tap"),
       Bool("skippable", "setup.skip takes it: false also for a step the mower chosen has to do (value_required "
                         "of a choice of the step list)"),
       Rows("skip_reasons", "Reasons setup.skip takes", {Text("id", "Name of the reason"), TextsField()}),
       Rows("inputs", "What setup.answer takes in values",
            {Text("name", "Key in values; in a step inputs_assign accept and delay_<part>, see x-setup.accept and "
                          "x-setup.delay; in a step wheels wheel, see x-setup.wheel"),
             Text("type", "choice or number", true, {"choice", "number"}),
             Bool("by_hand", "In a step driving_values: the file kept by hand sets this value and has the last word, "
                             "min and max are that value", false),
             Text("unit", "Unit of a number", false), Number("min", "", "Least number", false),
             Number("max", "", "Largest number", false),
             Number("platform", "", "In a step driving_values: the value the mower comes with. Above it, and above "
                                    "value, setup.answer takes STOP pressed on the mower shortly before", false),
             Rows("values", "Values of a choice", {Text("id", "The value"), TextsField()}, false),
             Bool("ask", "A question of the running step that waits for its answer: accept while ask of the step is "
                         "set, wheel while the part one_wheel of a step wheels turns one wheel, pressed while a "
                         "safety step saw nothing of the action of a part, go_on while a step stop_moving, ground or "
                         "blade waits to move again after an emergency of a press that it released"),
             Bool("advanced", "A setting beside the check, to be shown apart: the delays of a step inputs_assign"),
             {"value", Type::kAny, "", true, "The value given last, null before", {}, true, {}, ""}, TextsField()}),
       Rows("values", "What it measures, live while it runs and as it ended",
            {Text("id", "Name of the value"),
             {"value", Type::kAny, "", true, "A number, a text, or null before the first reading", {}, true, {}, ""},
             Text("unit", "Unit of a number, empty for a text"), Nullable(Number("min", "", "Least allowed")),
             Nullable(Number("max", "", "Most allowed")), Nullable(Bool("ok", "Within its bounds; null before it "
                                                                              "is judged")),
             TextsField()}),
       Rows("parts", "Its parts, each with a tick of its own",
            {Text("id", "Name of the part"),
             Text("state", "waiting for the one to do now", true, {"open", "waiting", "ok", "failed"}), TextsField()}),
       Rows("lines", "The inputs of the platform one by one as hw/inputs has them, live, in a step input or "
                     "inputs_assign; empty in other steps and where the driver has no hw/inputs",
            {Text("name", "The line as the hardware names it"),
             Text("role", "A key of x-setup.roles, empty for a line without a role"),
             Text("reason", "The emergency the hardware latches with it: stop, lift or collision; empty for none"),
             Bool("active", "Switched now; while the driver learns: the level of the line is high"),
             Bool("assigned", "In the table of the mower; false for a line the driver only watches while it learns"),
             Bool("held", "The hardware keeps it switched after the sensor is free, until the emergency is released"),
             Integer("delay_ms", "How long it has to stand before the hardware latches")}),
       Nullable(Object("ask", "What a running step inputs_assign proposes and waits for setup.answer {accept} with; "
                              "null else",
                       {Text("part", "The part it is for"), Text("line", "The line that changed, a name of lines[]"),
                        Bool("active_high", "The line went high with the action")})),
       Nullable(Object("progress", "Where a running step is, null without parts or rounds",
                       {Integer("n", "The part or round now, from 1"), Integer("of", "How many there are")})),
       Nullable(Number("ends_at", "unix s", "When the part of now gives up, null for no limit")),
       Nullable(Text("open", "A screen of the app to open for it, null for none", true, SetupOpens())),
       Nullable(image_fields),
       Nullable(Text("symbol", "A sign to draw without an image", true, SetupSymbols())),
       List("mark", "ids of robot_shape or of the app's derived parts (wheel_left, wheel_right, blade, antenna, "
                    "contacts, outline) to highlight",
            Type::kString),
       TextsField("name, help and fix of the step by language (de, en); en is the one to fall back to"),
       Nullable(Object("result", "How it ended the last time, null before",
                       {Bool("ok", "Passed"), Nullable(Text("reason", "A reason of SETUP_STEP, null with ok")),
                        Nullable(Text("message", "English text, null with ok")),
                        Nullable(Text("part", "The part it failed in")),
                        Nullable(Text("skip", "The reason of setup.skip of a skipped step")),
                        Nullable(Text("note", "The text of setup.skip")), Number("t", "unix s", "When"),
                        Integer("attempt", "The attempt it ended"),
                        Text("firmware", "Firmware of the boards then, empty while unknown")})),
       Bool("restart", "The program restarts the OS for it by itself: a step inputs_assign, summary or hardware for "
                       "its result, a step blade at its first start while the driver does not allow the blade, the "
                       "step firmware when its pass lets the OS write the firmware entry, a step of the firmware "
                       "measurement whose run starts by allowing the blade"),
       Nullable(Integer("operator_errors_left",
                        "Steps of the firmware measurement during a run: how many more operator errors (stopped, "
                        "not done, emergency and the like) one part of this step may have; at 0 the next one ends "
                        "the run and it starts again. null otherwise"))});
  return Object(
      "setup", "The state of the setup program",
      {Integer("version", "Goes up with every change of a step; setup.start, answer, skip and reset need the one "
                          "read last"),
       Text("platform", "The platform of the step list, as its driver reports it (hw/capabilities)"),
       Integer("catalog", "Counter of the step list of the platform: another one means other steps or images"),
       Nullable(Text("stage", "The first stage with a step still to do")),
       Nullable(Text("current", "The step that runs, else the first one still to do; null once complete")),
       Bool("complete", "Every step is ok or skipped"),
       Object("safety", "The lock of autonomous driving and mowing",
              {Bool("open", "The platform has a safety measurement and no safety step closed the lock"),
               Nullable(Text("date", "Its date, YYYY-MM-DD")),
               Nullable(Text("firmware", "With source program: the firmware of the boards when the summary passed; "
                                         "null else")),
               List("other_firmware",
                    "The safety steps that are ok and the summary that passed with other firmware than the boards "
                    "report now, ids in the order of steps; SETUP_NOTE with OTHER_FIRMWARE tells it once. A note "
                    "only: the lock stays as it is. Empty while the firmware is the same or a board has not told "
                    "it, without a summary of the program that passed, and where the driver judges the firmware "
                    "itself (firmware_source not empty)",
                    Type::kString),
               Nullable(Text("why", "While closed: NO_SAFETY_MEASUREMENT (no date), CHECK_FAILED (a safety step "
                                    "failed) or RESET (the program was reset, a summary did not pass after it wrote a date, or its file "
                                    "could not be read)",
                             true, {"NO_SAFETY_MEASUREMENT", "CHECK_FAILED", "RESET"})),
               Nullable(Text("source", "Who gave the date: hand (the file kept by hand or the platform) or program "
                                       "(the summary of the setup program); null without one",
                             true, {"hand", "program"})),
               Closed(),
               Nullable(Text("firmware_source",
                             "Why the driver lets this firmware drive, firmware_source of hw/capabilities: listed, "
                             "measured (an owner's measurement on this device), older, none, empty until every board "
                             "reported; null before hw/capabilities",
                             true, {"", "listed", "measured", "older", "none"}))}),
       Object("firmware", "The owner measurement of firmware (steps with firmware); setup.firmware.export gives "
                          "all of it",
              {Bool("offered", "Its steps are shown: firmware_source none or older, or firmware_measure_force"),
               Bool("force", "firmware_measure_force of the setup program: it measures listed firmware too and "
                             "writes nothing"),
               Bool("device", "hw/capabilities has a device_hash"),
               Integer("passed", "Runs passed in a row"), Integer("needed", "Runs needed in a row: 1, 2 after a "
                                                                            "run that failed"),
               Integer("failed", "Runs that failed for real since the last reset"),
               Integer("runs", "Runs kept for the export"),
               Nullable(Text("written", "The entry of measured_firmware the program wrote, null for none"))}),
       Bool("restart_pending", "A step waits for a restart of the OS"),
       Rows("stages", "The stages with steps, in their order",
            {Text("id", "A key of x-setup.stages"), Text("state", "Of all its steps together", true, SetupStates()),
             TextsField()}),
       step});
}

EventEntry SetupStepEvent() {
  const auto failed = [](std::string code, std::string text, std::vector<Field> fields, UserTexts texts) {
    return Reason(std::move(code), "warning", "user", std::move(text), std::move(fields), std::move(texts));
  };
  EventEntry entry = {"SETUP_STEP", "setup", "A step of the setup program ended",
          Rated(false, {Text("step", "The step"), Text("state", "How it ended", true, {"ok", "failed", "skipped"}),
                        Integer("attempt", "The attempt that ended"),
                        Text("skip", "With skipped: the reason of setup.skip", false),
                        Text("note", "With skipped: the text of setup.skip", false)}),
          {failed("NOT_SEEN", "The OS did not see what the part asked for within its time", {Part()},
                  Both({"Nichts gesehen",
                        "Der Mäher hat den Handgriff nicht bemerkt. Der Sensor oder sein Kabel meldet nichts.",
                        "Prüfe Stecker und Kabel, führe den Handgriff deutlich aus und wiederhole den Schritt."},
                       {"Nothing seen", "The mower didn't notice the action. The sensor or its cable reports nothing.",
                        "Check plug and cable, do the action clearly and repeat the step."})),
           failed("WRONG_INPUT", "Another input switched than the one the part asked for",
                  {Part(), Text("seen", "The input that switched", false)},
                  Both({"Anderer Eingang",
                        "Statt des erwarteten Eingangs hat ein anderer geschaltet. Die Sensoren sind vertauscht "
                        "angeschlossen oder falsch zugeordnet.",
                        "Prüfe die Anschlüsse der Sensoren und wiederhole dann den Schritt."},
                       {"Another input",
                        "Another input switched than the one expected. The sensors are plugged in the wrong way "
                        "round or assigned wrongly.",
                        "Check where the sensors are plugged in, then repeat the step."})),
           failed("NO_EMERGENCY",
                  "The input switched, or the silence or end of the driver came, but the emergency of the step did "
                  "not follow within its limit",
                  {Part(), Number("limit", "s", "The limit", false)},
                  Both({"Kein Notaus",
                        "Der Auslöser kam, aber der Mäher hat nicht rechtzeitig den Notaus gemeldet. So würde er im "
                        "Betrieb nicht anhalten.",
                        "Lass den Mäher nicht fahren. Prüfe Zuordnung und Einstellung des Auslösers und wiederhole "
                        "dann den Schritt."},
                       {"No emergency stop",
                        "The trigger came, but the mower didn't report the emergency stop in time. It wouldn't stop "
                        "like this in use.",
                        "Don't let the mower drive. Check how the trigger is assigned and set, then repeat."})),
           failed("STOPPED_EARLY", "A short switch of the input brought the emergency already", {Part()},
                  Both({"Stoppt zu früh",
                        "Schon ein kurzes Auslösen hat den Notaus gebracht. Im Betrieb würde der Mäher bei jeder "
                        "Unebenheit stehen bleiben.",
                        "Prüfe die Verzögerung des Eingangs und wiederhole dann den Schritt."},
                       {"Stops too early",
                        "A short trigger brought the emergency stop already. In use the mower would stop at every "
                        "bump.",
                        "Check the delay of the input, then repeat."})),
           failed("LINE_SILENT", "A line of the role did not switch in the whole step",
                  {Part(), List("lines", "The lines that did not switch", Type::kString, false)},
                  Both({"Leitung blieb stumm",
                        "Eine Leitung dieses Eingangs hat bei keinem Handgriff geschaltet. Ein Sensor oder ein "
                        "Kontakt eines Paars ist defekt oder nicht angeschlossen.",
                        "Löse jeden Sensor einzeln aus. Bleibt die Leitung stumm, prüfe Sensor, Stecker und Kabel."},
                       {"Line stayed silent",
                        "A line of this input did not switch with any action. A sensor or one contact of a pair is "
                        "broken or not connected.",
                        "Trigger every sensor on its own. If the line stays silent, check sensor, plug and cable."})),
           failed("NO_LINE", "No line changed within the time of the part", {Part()},
                  Both({"Keine Leitung gesehen",
                        "Beim Handgriff hat keine der beobachteten Leitungen gewechselt. Der Sensor ist nicht "
                        "angeschlossen, defekt oder hängt an einem Anschluss, den der Mäher nicht beobachtet.",
                        "Prüfe Stecker und Kabel des Sensors und wiederhole dann den Schritt."},
                       {"No line seen",
                        "None of the lines watched changed with the action. The sensor is not connected, broken, or "
                        "on a connector the mower does not watch.",
                        "Check plug and cable of the sensor, then repeat."})),
           failed("AMBIGUOUS", "More than one line changed with the action of the part",
                  {Part(), List("lines", "The lines that changed", Type::kString, false)},
                  Both({"Mehrere Leitungen",
                        "Beim Handgriff haben mehrere Leitungen zugleich gewechselt. So lässt sich der Sensor keiner "
                        "Leitung zuordnen.",
                        "Löse nur einen Sensor aus, lass die anderen in Ruhe und wiederhole dann den Schritt."},
                       {"More than one line",
                        "More than one line changed with the action, so the sensor can't be put to one line.",
                        "Trigger one sensor only and leave the others alone, then repeat."})),
           failed("FLUTTER", "A line changed while nothing was to be touched",
                  {List("lines", "The lines that changed", Type::kString, false)},
                  Both({"Leitung unruhig",
                        "Eine Leitung wechselt, ohne dass jemand etwas berührt. Ein Sensor oder Kabel hat einen "
                        "Wackelkontakt.",
                        "Berühre den Mäher nicht. Prüfe die genannte Leitung, ihren Stecker und Sensor und wiederhole "
                        "dann den Schritt."},
                       {"Line unsteady",
                        "A line changes while nobody touches anything. A sensor or cable has a loose contact.",
                        "Don't touch the mower. Check the line named, its plug and sensor, then repeat."})),
           failed("NOT_APPLIED",
                  "After the restart the driver does not show what the step wrote: hw/inputs the table of "
                  "inputs_assign, hw/capabilities the date and stand time of summary",
                  {Text("key", "A setting the file kept by hand sets as well", false)},
                  Both({"Nicht übernommen",
                        "Nach dem Neustart arbeitet der Mäher nicht mit dem, was der Schritt eingetragen hat. Ein "
                        "Eintrag in der von Hand gepflegten Gerätedatei hat Vorrang.",
                        "Prüfe den genannten Eintrag in der Gerätedatei des Mähers oder entferne ihn und wiederhole "
                        "dann den Schritt."},
                       {"Not applied",
                        "After the restart the mower does not work with what the step wrote. An entry in the device "
                        "file kept by hand comes first.",
                        "Check or remove the entry named in the device file of the mower, then repeat the step."})),
           failed("RESTART_FAILED", "The OS was not back within the time after the restart the step asked for",
                  {Number("limit", "s", "The time it had", false)},
                  Both({"Neustart blieb aus", "MowBite OS ist nicht rechtzeitig neu gestartet.",
                        "Starte MowBite OS von Hand neu und wiederhole dann den Schritt."},
                       {"No restart", "MowBite OS did not restart in time.",
                        "Restart MowBite OS by hand, then repeat the step."})),
           failed("WRONG_SIGN", "The IMU showed the move the other way round", {Part()},
                  Both({"Falsche Richtung",
                        "Der Lagesensor hat die Bewegung in die andere Richtung gemeldet. Er ist anders eingebaut "
                        "als eingestellt.",
                        "Ändere die Einbaulage des Sensors in den Einstellungen der Plattform und wiederhole dann den "
                        "Schritt."},
                       {"Wrong direction",
                        "The motion sensor reported the move the other way round. It is mounted another way than "
                        "set.",
                        "Change the mounting of the sensor in the settings of the platform, then repeat."})),
           failed("NO_START", "The wheels or the blade did not turn within the time after the first command",
                  {Part(), Number("rpm", "rpm", "A blade: the fastest it turned", false)},
                  Both({"Läuft nicht an",
                        "Räder oder Messer haben sich auf den Befehl nicht oder zu langsam gedreht.",
                        "Prüfe, ob der Mäher frei aufgebockt ist und die Motoren angeschlossen sind, und wiederhole "
                        "dann den Schritt."},
                       {"Not starting", "The wheels or the blade didn't turn on the command, or too slowly.",
                        "Check that the mower is propped up freely and the motors are connected, then repeat."})),
           failed("STARTED_AGAIN", "A wheel or the blade turned while nothing was to turn: after the stop or the "
                  "release",
                  {Part(), Number("speed", "m/s", "The fastest wheel then", false),
                   Number("rpm", "rpm", "The blade then", false)},
                  Both({"Wieder angelaufen",
                        "Ein Rad oder das Messer hat sich gedreht, obwohl es stehen musste. So würde der Mäher nach "
                        "einem Stopp von selbst weiterlaufen.",
                        "Lass den Mäher nicht fahren. Prüfe Platine und Treiber und wiederhole dann den Schritt."},
                       {"Started again",
                        "A wheel or the blade turned while it had to stand. Like this the mower would go on by itself "
                        "after a stop.",
                        "Don't let the mower drive. Check board and driver, then repeat."})),
           failed("NO_RESTART", "After the release a new command did not turn the wheels within its time", {Part()},
                  Both({"Kein Anlauf nach Freigabe",
                        "Nach der Freigabe hat ein neuer Fahrbefehl die Räder nicht gedreht.",
                        "Prüfe den Notaus in der App, hebe ihn auf und wiederhole dann den Schritt."},
                       {"No start after the release", "After the release a new command didn't turn the wheels.",
                        "Check the emergency stop in the app and release it, then repeat."})),
           failed("WRONG_DIRECTION", "A part turned the wheels the other way than asked", {Part()},
                  Both({"Falsche Drehrichtung",
                        "Ein Rad hat sich andersherum gedreht als verlangt.",
                        "Prüfe die Anschlüsse der Motoren und die Drehrichtung in den Einstellungen der Plattform."},
                       {"Wrong direction", "A wheel turned the other way round than asked.",
                        "Check the plugs of the motors and their direction in the settings of the platform."})),
           failed("WRONG_WHEEL", "In the part one_wheel the answer or the odometry named another wheel than the right",
                  {Part(), Text("answer", "The wheel the user named", false)},
                  Both({"Falsches Rad",
                        "Es hat sich ein anderes Rad gedreht als das rechte. Die Motoren sind vertauscht.",
                        "Tausche die Anschlüsse der Motoren oder ändere die Seiten in den Einstellungen der Plattform "
                        "und wiederhole dann den Schritt."},
                       {"Wrong wheel", "Another wheel than the right one turned. The motors are swapped.",
                        "Swap the plugs of the motors or the sides in the settings of the platform, then repeat."})),
           failed("DATUM", "The map did not take the datum the step measured (map/set_datum refused or no answer)",
                  {},
                  Both({"Bezugspunkt nicht gespeichert",
                        "Die Position war genau, aber der Mäher konnte den Bezugspunkt des Gartens nicht speichern.",
                        "Starte MowBite OS neu und wiederhole dann den Schritt."},
                       {"Reference point not stored",
                        "The position was exact, but the mower couldn't store the reference point of the garden.",
                        "Restart MowBite OS, then repeat."})),
           failed("NOT_RELEASED", "The emergency the step brought did not end with the release of the program",
                  {Part()},
                  Both({"Freigabe gescheitert",
                        "Der Notaus des Schritts ließ sich nicht aufheben.",
                        "Hebe den Notaus in der App auf und wiederhole dann den Schritt."},
                       {"Release failed", "The emergency stop of the step couldn't be released.",
                        "Release the emergency stop in the app, then repeat."})),
           failed("NO_RETURN", "The driver was not back within return_max after hw/end",
                  {Number("limit", "s", "The limit", false)},
                  Both({"Treiber nicht zurück",
                        "Der Treiber der Platine ist nach seinem Ende nicht rechtzeitig neu gestartet.",
                        "Starte MowBite OS neu und wiederhole dann den Schritt."},
                       {"Driver not back", "The driver of the board didn't start again in time after its end.",
                        "Restart MowBite OS, then repeat."})),
           failed("DRIVER_REFUSED", "The driver refused hw/silence or hw/end, or ended the silence too early",
                  {Text("code", "Its code: READ_ONLY, OUT_OF_RANGE, CHARGING, BLADE, BUSY or NO_ANSWER; ENDED_EARLY for "
                                "a silence that ended before its time", false), Part()},
                  Both({"Platine lehnt ab",
                        "Der Treiber der Platine hat die Prüfung abgelehnt, etwa weil der Mäher lädt oder das "
                        "Messer läuft.",
                        "Nimm den Mäher vom Dock, lass das Messer stehen und wiederhole dann den Schritt."},
                       {"Board refused", "The driver of the board refused the check, for instance because the mower "
                                         "charges or the blade runs.",
                        "Take the mower off the dock, let the blade stand, then repeat."})),
           failed("LOGIC_REFUSED", "The logic did not take the step into SETUP in time or ended SETUP during it",
                  {Text("mower_state", "current_state of the mower then", false), Part()},
                  Both({"Mäher nicht bereit",
                        "Der Mäher hat den Prüfschritt nicht angenommen oder abgebrochen: er ist unterwegs, lädt "
                        "oder steht im Notaus.",
                        "Nimm den Mäher vom Dock, hebe den Notaus auf und wiederhole dann den Schritt."},
                       {"Mower not ready",
                        "The mower didn't take the step or ended it: it is on its way, charges or has an emergency "
                        "stop.",
                        "Take the mower off the dock, release the emergency stop, then repeat."})),
           failed("RELEASED", "setup.keep of the client that started it stayed away: the app lost its connection or let "
                              "go of the step", {Part()},
                  Both({"Verbindung verloren",
                        "Die App hat den Schritt nicht mehr begleitet, deshalb hat der Mäher angehalten.",
                        "Lass die App offen, prüfe die Verbindung und wiederhole dann den Schritt."},
                       {"Connection lost", "The app stopped following the step, so the mower stopped.",
                        "Keep the app open and check the connection, then repeat."})),
           failed("EMERGENCY", "An emergency the step did not ask for came up",
                  {Text("emergency", "The emergencies, by the names of x-emergency-bits", false), Part()},
                  Both({"Notaus",
                        "Ein Notaus hat den Schritt beendet.",
                        "Sieh dir den Grund in der App an, hebe den Notaus auf und wiederhole den Schritt."},
                       {"Emergency stop", "An emergency stop ended the step.",
                        "See the reason in the app, release the emergency stop and repeat the step."})),
           failed("LIMIT", "A value is outside of its bounds",
                  {Part(), Text("value_id", "id of the value in values[] of the step", false),
                   {"value", Type::kAny, "", false, "What was measured", {}, true, {}, ""},
                   Number("limit", "", "The bound it broke", false), Text("unit", "Unit of both", false)},
                  Both({"Wert außerhalb",
                        "Ein Messwert liegt außerhalb seiner Grenze. Die Liste der Werte zeigt, welcher.",
                        "Behebe die Ursache am genannten Wert und wiederhole dann den Schritt."},
                       {"Value out of bounds", "A value is outside of its bound. The list of values shows which.",
                        "Fix the cause at the value named, then repeat the step."})),
           failed("NO_STANDSTILL", "The mower did not stand still within 3 s of the last command or of the trigger",
                  {Part(), {"value", Type::kAny, "", false, "What was measured", {}, true, {}, ""}},
                  Both({"Bleibt nicht stehen",
                        "Der Mäher ist nach dem Stopp nicht zum Stillstand gekommen.",
                        "Lass den Mäher nicht fahren. Prüfe Platine, Antrieb und die Einstellungen der Plattform."},
                       {"Does not stop", "The mower did not come to a standstill after the stop.",
                        "Don't let the mower drive. Check board, drive and the settings of the platform."})),
           failed("NO_DATA", "A source the step needs sent nothing",
                  {Text("source", "hw/status, hw/inputs, hw/capabilities, imu/data or gps/quality", false),
                   Part()},
                  Both({"Keine Daten",
                        "Der Mäher bekommt für diesen Schritt keine Daten von Platine, Lagesensor oder GPS.",
                        "Schalte den Mäher ein, prüfe die Kabel und wiederhole dann den Schritt."},
                       {"No data", "The mower gets no data from board, motion sensor or GPS for this step.",
                        "Switch the mower on, check the cables, then repeat."})),
           failed("NO_RTK", "No position of the solution, accuracy and rate asked for within the timeout, or the RTK "
                  "fix was lost in a step on the ground",
                  {Part()},
                  Both({"Keine genaue Position",
                        "Der Mäher hat in der Zeit keine genaue Position bekommen.",
                        "Sorge für freie Sicht zum Himmel, prüfe die Korrekturdaten und wiederhole dann den Schritt."},
                       {"No exact position", "The mower didn't get an exact position in time.",
                        "Give it a free view of the sky, check the correction data, then repeat."})),
           failed("NOT_OPENED",
                  "A step with firmware: the driver did not let the measurement drive (FIRMWARE_INCOMPATIBLE stayed), "
                  "its latch was not released within its time, or the driver latched the firmware again while the "
                  "step ran (its guard ended the measurement)",
                  {Part()},
                  Both({"Messung nicht frei",
                        "Der Treiber hat die Messung nicht zugelassen oder beendet. Firmware oder Gerätekennung "
                        "passen nicht zu dem, was er meldet, oder seine Verbindung zur Platine hing kurz.",
                        "Starte den Mäher neu und wiederhole die Messung."},
                       {"Measurement not let through",
                        "The driver did not let the measurement run or ended it. Firmware or device id don't fit what "
                        "it reports, or its link to the board hung for a moment.",
                        "Restart the mower and repeat the measurement."})),
           Reason("RUN_AGAIN", "info", "user",
                  "The run passed, but after a run that failed more runs in a row have to pass: the steps with "
                  "firmware are open again",
                  {Integer("passed", "Runs passed in a row", false), Integer("needed", "Runs needed in a row", false)},
                  Both({"Noch ein Lauf",
                        "Dieser Lauf ist bestanden. Weil ein früherer durchgefallen ist, muss noch einer in Folge "
                        "bestehen.",
                        "Wiederhole die Messung von vorn."},
                       {"One more run",
                        "This run passed. Because an earlier one failed, another one has to pass in a row.",
                        "Repeat the measurement from the start."})),
           failed("FIRMWARE_CHANGED", "The firmware or the device id changed during the run: it does not count", {},
                  Both({"Firmware gewechselt", "Während der Messung hat sich die gemeldete Firmware geändert.",
                        "Wiederhole die Messung von vorn."},
                       {"Firmware changed", "The firmware reported changed during the measurement.",
                        "Repeat the measurement from the start."})),
           Reason("STOPPED", "info", "user",
                  "Ended with setup.abort, or the answer to go_on was no or did not come", {},
                  Both({"Abgebrochen", "Der Schritt wurde abgebrochen.", "Starte den Schritt erneut."},
                       {"Stopped", "The step was stopped.", "Start the step again."})),
           Reason("INTERRUPTED", "info", "user", "The OS restarted while the step ran", {},
                  Both({"Unterbrochen", "MowBite OS wurde neu gestartet, während der Schritt lief.",
                        "Starte den Schritt erneut."},
                       {"Interrupted", "MowBite OS restarted while the step ran.", "Start the step again."})),
           Reason("NOT_DONE", "info", "user",
                  "The step saw nothing of the action of a part, and the answer to pressed was no or did not come: "
                  "the step is open again and the lock stays as it was",
                  {Part()},
                  Both({"Nicht gemacht", "Der Handgriff wurde nicht gemacht. Die Prüfung zählt nicht.",
                        "Wiederhole den Schritt und führe den Handgriff in der angezeigten Zeit aus."},
                       {"Not done", "The action wasn't done. The check doesn't count.",
                        "Repeat the step and do the action within the time shown."})),
           Reason("OUTDATED", "info", "user",
                  "What the step waited for no longer holds (calibration: a new drive, or a value of it set again): "
                  "the step is open again",
                  {},
                  Both({"Nicht mehr aktuell", "Was dieser Schritt geprüft hat, gilt nicht mehr.",
                        "Erledige den Schritt erneut oder überspringe ihn."},
                       {"Out of date", "What this step checked no longer holds.",
                        "Do the step again or skip it."}))},
          "warning", "user"};
  for (auto& reason : entry.reasons) reason.closes = ClosingReasons().count(reason.code) > 0;
  return entry;
}

EventEntry SetupProgramEvent() {
  return {"SETUP", "setup", "The setup program reached a mark",
          {Text("what", "stage_done: every step of stage is ok or skipped; complete: every step is; reset: "
                        "setup.reset took all results back; safety_closed: a safety step failed and closed the lock "
                        "of autonomous driving and mowing; safety_opened: the lock is open (again); blade_allowed: the "
                        "first start of a step blade allowed the blade, the OS restarts and the step waits for its "
                        "next start; platform: setup.platform.set chose another mower, every result is taken back, "
                        "the lock closes with a reset and the OS restarts as that mower; firmware_measured: a step "
                        "firmware wrote measured_firmware and the driver drives with it; firmware_revoked: a run that "
                        "failed took it out again (the OS restarts)",
                true, {"stage_done", "complete", "reset", "safety_closed", "safety_opened", "blade_allowed",
                       "platform", "firmware_measured", "firmware_revoked"}),
           Text("stage", "With stage_done: the stage", false),
           Text("step", "With safety_closed: the step that failed; with blade_allowed: the step blade", false),
           Text("cause", "With safety_closed: its reason of SETUP_STEP", false),
           Text("date", "With safety_opened by a step summary: the date it wrote", false),
           Text("platform", "With platform: the mower chosen", false),
           Text("from", "With platform: the mower before, empty in the stage of the choice", false),
           Text("entry", "With firmware_measured and firmware_revoked: the entry of measured_firmware", false)},
          {}};
}

EventEntry SetupNoteEvent() {
  return {"SETUP_NOTE", "setup", "The setup program has something to tell that closes nothing",
          Rated(true, {Text("firmware", "With OTHER_FIRMWARE: the firmware of the boards now", false),
                       Text("measured", "With OTHER_FIRMWARE: the firmware the summary passed with", false),
                       List("steps", "With OTHER_FIRMWARE: other_firmware of safety in the state", Type::kString,
                            false)}),
          {Reason("OTHER_FIRMWARE", "warning", "auto",
                  "The boards report other firmware than the safety steps and the summary ran with: once for every "
                  "such firmware. Driving and mowing stay as they are; the note goes once the safety steps and the "
                  "summary passed with this firmware",
                  {},
                  Both({"Andere Firmware",
                        "Die Platine meldet eine andere Firmware als bei der Sicherheitsmessung dieses Mähers. "
                        "Fahren und Mähen bleiben frei, gemessen ist diese Firmware aber nicht.",
                        "Wiederhole die Sicherheitsschritte und die Zusammenfassung der Einrichtung."},
                       {"Other firmware",
                        "The board reports other firmware than the safety measurement of this mower ran with. "
                        "Driving and mowing stay free, but this firmware is not measured.",
                        "Repeat the safety steps and the summary of the setup."}))},
          "warning", "auto"};
}

EventEntry SetupRefused() {
  const auto refused = [](std::string code, std::string text, std::vector<Field> fields, UserTexts texts) {
    return Reason(std::move(code), "info", "user", std::move(text), std::move(fields), std::move(texts));
  };
  EventEntry entry = {"SETUP_REFUSED", "answer",
                      "A method setup.* was refused: the data of its -32600, never an event",
          Rated(true, {Text("event", "Always SETUP_REFUSED")}),
          {refused("UNKNOWN_STEP", "The step list has no step of this name", {Text("step", "The name", false)},
                   Both({"Schritt unbekannt", "Diesen Schritt gibt es auf diesem Mäher nicht.",
                         "Öffne die Einrichtung neu."},
                        {"Unknown step", "This mower has no such step.", "Open the setup again."})),
           refused("VERSION", "The state changed since the version the call names",
                   {Integer("version", "The version now", false)},
                   Both({"Stand veraltet", "Die Einrichtung hat sich inzwischen geändert.",
                         "Aktualisiere die Ansicht und versuche es noch einmal."},
                        {"State out of date", "The setup changed in the meantime.",
                         "Refresh the view and try again."})),
           refused("LOCKED", "A step this one needs is not ok",
                   {List("needs", "The steps to do first", Type::kString, false)},
                   Both({"Noch gesperrt", "Dieser Schritt braucht zuerst einen anderen bestandenen Schritt.",
                         "Schließe zuerst den genannten Schritt ab."},
                        {"Still locked", "This step needs another step passed first.",
                         "Finish the step named first."})),
           Busy("info"),
           FirmwareLocked(),
           refused("CONFIRM_MISSING", "setup.start does not name every point of confirm[] of the step",
                   {List("missing", "The points that are missing", Type::kString, false)},
                   Both({"Bestätigung fehlt", "Vor dem Start müssen alle Punkte bestätigt sein.",
                         "Prüfe und bestätige alle Punkte."},
                        {"Confirmation missing", "Every point has to be confirmed before the start.",
                         "Check and confirm every point."})),
           refused("NOT_SKIPPABLE", "The step cannot be skipped", {},
                   Both({"Nicht überspringbar", "Dieser Schritt lässt sich nicht überspringen.",
                         "Führe den Schritt aus."},
                        {"Can't be skipped", "This step can't be skipped.", "Do the step."})),
           refused("INVALID_VALUE", "A value of setup.answer or the reason of setup.skip is not one the step takes",
                   {Text("name", "The input or field", false)},
                   Both({"Wert ungültig", "Der eingegebene Wert passt nicht zu diesem Schritt.",
                         "Wähle einen Wert aus dem angezeigten Bereich."},
                        {"Invalid value", "The value entered doesn't fit this step.",
                         "Pick a value from the range shown."})),
           refused("STOP_NEEDED", "A step driving_values: a value looser than the mower comes with, and STOP was not "
                                  "pressed on the mower within within_s before",
                   {Text("name", "The first input it is about"),
                    Integer("within_s", "How long a press of STOP counts, in seconds")},
                   Both({"STOP am Mäher drücken",
                         "Lockerere Werte als ab Werk gehen nur, wenn du kurz vorher STOP am Mäher gedrückt hast.",
                         "Drücke STOP am Mäher, hebe den Notaus auf und speichere noch einmal. Kommt STOP nicht an, "
                         "ordne zuerst die Sensoren zu."},
                        {"Press STOP on the mower",
                         "Values looser than the mower comes with need STOP pressed on the mower shortly before.",
                         "Press STOP on the mower, release the emergency stop and save again. If STOP doesn't "
                         "arrive, assign the sensors first."})),
           refused("NOT_STARTER", "Another client started the step that runs: setup.keep, the answer to wheel and the "
                                  "yes to go_on count only from the client of its setup.start, the same response "
                                  "topic and account. setup.abort and the no to go_on are free to all",
                   {Text("step", "The step that runs")},
                   Both({"Nicht hier gestartet",
                         "Dieser Schritt wurde auf einem anderen Gerät gestartet, oder die App wurde seitdem neu "
                         "geöffnet.",
                         "Mach auf dem anderen Gerät weiter, oder brich den Schritt ab und starte ihn hier neu."},
                        {"Not started here",
                         "This step was started on another device, or the app was opened again since then.",
                         "Go on with the other device, or cancel the step and start it again here."})),
           refused("WRONG_METHOD", "The step is not done with this method: see start and inputs of the step", {},
                   Both({"So nicht möglich", "Dieser Schritt wird auf andere Weise erledigt.",
                         "Öffne die Einrichtung neu und folge der Anzeige."},
                        {"Not possible this way", "This step is done another way.",
                         "Open the setup again and follow what it shows."})),
           refused("EMERGENCY", "An emergency stands: a step that restarts the OS or moves the wheels needs none", {},
                   Both({"Notaus aktiv",
                         "Dieser Schritt startet MowBite OS neu oder dreht die Räder. Das geht nur ohne Notaus.",
                         "Hebe den Notaus auf und starte dann den Schritt."},
                        {"Emergency stop is on",
                         "This step restarts MowBite OS or turns the wheels. That takes a mower without an emergency "
                         "stop.",
                         "Release the emergency stop, then start the step."})),
           refused("PLATFORM_FIXED", "The installation fixed the platform (MOWBITE_PLATFORM): setup.platform.set takes "
                   "no other", {},
                   Both({"Mäher fest eingestellt", "Die Installation legt fest, welcher Mäher das ist.",
                         "Installiere MowBite OS für den anderen Mäher neu."},
                        {"Mower set by the installation", "The installation sets which mower this is.",
                         "Install MowBite OS again for the other mower."})),
           refused("UNKNOWN_PLATFORM", "The image has no platform of this name: see setup.platforms",
                   {Text("platform", "The name", false)},
                   Both({"Unbekannter Mäher", "Diese Version von MowBite OS kennt den Mäher nicht.",
                         "Wähle einen Mäher aus der Liste."},
                        {"Unknown mower", "This version of MowBite OS doesn't know the mower.",
                         "Pick a mower from the list."})),
           refused("PORT_UNKNOWN", "setup.ports does not list this port", {Text("port", "The port", false)},
                   Both({"Anschluss unbekannt", "Diesen Anschluss gibt es am Mäher nicht.",
                         "Lade die Liste der Anschlüsse neu."},
                        {"Unknown port", "The mower has no such port.", "Reload the list of ports."})),
           refused("PORT_IN_USE", "A node of the platform uses the port or another process holds it",
                   {Text("port", "The port", false), Text("node", "The node that uses it", false),
                    List("by", "Names of the processes that hold it", Type::kString, false)},
                   Both({"Anschluss belegt", "Ein Treiber oder ein anderes Programm nutzt diesen Anschluss.",
                         "Wähle einen freien Anschluss."},
                        {"Port in use", "A driver or another program uses this port.", "Pick a free port."})),
           refused("PORT_NOT_OPENED", "The port could not be opened for listening",
                   {Text("port", "The port", false), Text("error", "What the system said", false)},
                   Both({"Anschluss nicht lesbar", "Der Anschluss ließ sich zum Mithören nicht öffnen.",
                         "Stecke das Gerät neu ein und versuche es noch einmal."},
                        {"Port not readable", "The port could not be opened for listening.",
                         "Plug the device in again and try again."})),
           refused("LISTENING", "Another setup.ports.listen runs", {Text("port", "Its port", false)},
                   Both({"Hört schon mit", "Gerade wird schon an einem Anschluss mitgehört.",
                         "Warte, bis das Ergebnis da ist."},
                        {"Already listening", "Another port is being listened to right now.",
                         "Wait for its result."})),
           DriverMissing("info"), NotWritable("error")},
          "info", "user"};
  for (auto& reason : DriveBlocks()) entry.reasons.push_back(std::move(reason));
  for (auto& reason : SummaryBlocks()) entry.reasons.push_back(std::move(reason));
  for (auto& reason : FirmwareBlocks()) entry.reasons.push_back(std::move(reason));
  return entry;
}

EventEntry SetupBlocked() {
  EventEntry entry = {"SETUP_BLOCKED", "answer",
          "The reasons of blocked[] of a step of setup.get and setup/json: what keeps it from going on right now; "
          "never an event",
          {Text("reason", "Why: a fixed name in capitals"), Text("message", "English text")},
          {NotWritable("error"), DriverMissing("warning"), Busy("info"), FirmwareLocked(),
           Reason("EMERGENCY", "info", "user", "An emergency is latched that the program does not release itself", {},
                  Both({"Notaus zurücksetzen", "Ein Notaus ist noch aktiv. Erst danach geht es weiter.",
                        "Hebe den Notaus in der App auf."},
                       {"Release the emergency stop", "An emergency stop is still on. It goes on only after it.",
                        "Release the emergency stop in the app."})),
           Reason("INPUT_ACTIVE", "info", "user",
                  "The input of the part is still switched: before its action, or after it while its emergency waits "
                  "for the input to be free",
                  {},
                  Both({"Noch ausgelöst", "Der Eingang ist noch ausgelöst. Es geht weiter, sobald er in Ruhe ist.",
                        "Lass die Taste oder den Stoßfänger los oder setze den Mäher ab."},
                       {"Still switched", "The input is still switched. It goes on once it is at rest.",
                        "Let go of the button or bumper, or put the mower down."})),
           Reason("NO_DATA", "warning", "user", "A source the step needs sends nothing",
                  {Text("source", "imu/data or gps/absolute_pose", false)},
                  Both({"Keine Daten", "Lagesensor oder GPS liefern gerade keine Daten.",
                        "Schalte den Mäher ein und prüfe die Kabel."},
                       {"No data", "Motion sensor or GPS send no data right now.",
                        "Switch the mower on and check the cables."}))},
          "info", "user"};
  for (auto& reason : DriveBlocks()) entry.reasons.push_back(std::move(reason));
  for (auto& reason : SummaryBlocks()) entry.reasons.push_back(std::move(reason));
  for (auto& reason : FirmwareBlocks()) entry.reasons.push_back(std::move(reason));
  return entry;
}

}  // namespace mowbite_api

#include <map>
#include <set>

#include "fields.h"
#include "internal.h"
#include "mowbite_api/catalog.h"

namespace mowbite_api {

namespace {

Field Number(std::string name, std::string unit, std::string text, bool required = false) {
  return {std::move(name), Type::kNumber, std::move(unit), required, std::move(text), {}, false, {}, ""};
}

Field Integer(std::string name, std::string unit, std::string text, bool required = false) {
  return {std::move(name), Type::kInteger, std::move(unit), required, std::move(text), {}, false, {}, ""};
}

Field Text(std::string name, std::string text, bool required = false, std::vector<std::string> values = {}) {
  return {std::move(name), Type::kString, "", required, std::move(text), std::move(values), false, {}, ""};
}

Field Bool(std::string name, std::string text, bool required = true) {
  return {std::move(name), Type::kBoolean, "", required, std::move(text), {}, false, {}, ""};
}

Field List(std::string name, std::string text, bool required = true) {
  return {std::move(name), Type::kArray, "", required, std::move(text), {}, false, {}, ""};
}

// A list of names.
Field Names(std::string name, std::string text) {
  Field field = List(std::move(name), std::move(text));
  field.items = Type::kString;
  return field;
}

Field Limit(std::string unit) {
  return Number("limit", std::move(unit), "The limit the value went past, in the unit of the value");
}

Field Distance() {
  return Number("distance", "m", "The distance the reason is about");
}

Field Seconds() {
  return Number("seconds", "s", "How long it lasted");
}

// A path of mowing that got stuck pauses: how often the mower backed out at that place first, and why the last
// backing out did not free it (the reason of that leg, e.g. TIMEOUT when the mower did not move backwards either).
Field StuckTries() {
  return Integer("backed_out", "", "How often the mower backed out at that place before it paused");
}

Field StuckBack() {
  return Text("back", "Why backing out did not free it: how that leg ended");
}

// A turn at the start of a way the follower refused, or a start the planner refused with the body out of its room
// (OUTSIDE): where the follower found room, and what getting free did.
Field Escape() {
  return Number("escape", "m", "How far the mower got free along its way: ahead (above 0) or back (below 0)");
}

Field EscapeWay() {
  return Text("escape_way",
              "Which way it got free: straight ahead, on an arc ahead to the left or the right, straight back", false,
              {"ahead", "left", "right", "back"});
}

Field EscapeTry() {
  return Integer("escape_try", "", "Which try to get free at this place, up to 3");
}

Field EscapeResult() {
  return Text("escape_result",
              "In mowing and on the way home: freed after getting free there, failed when 3 tries at the place did "
              "not help, none was left or getting free did not work, none when there was no way out (none found, "
              "backwards without a watch sensor that sees, no good pose)",
              false, {"freed", "failed", "none"});
}

Field Temperature() {
  return Number("temperature", "°C", "The temperature it measured");
}

using fields::Rated;

// Why the planner gave no way to the docking station, one of its reasons in x-reasons.
Field PlannerCause(bool required) {
  return Text("cause", "Why the planner gave no way: it did not answer in time, or is not running", required,
              {"PLANNER_TIMEOUT", "PLANNER_MISSING"});
}

Field DockingCause();
Field MarkerDetail();
Field Guide();

// The tries of docking in DOCKING_RETRY and DOCKING_FAILED, whatever the reason; cause and direct_blocked come with
// approach_failed where the planner gave no way, cause and detail with dock_failed where the dock camera failed or a
// docking test was refused.
std::vector<Field> DockingTries() {
  return Rated(true, {Integer("attempts", "", "Tries of docking so far"), DockingCause(),
                      Bool("direct_blocked",
                           "With a cause of the planner, where the mower may drive straight to the station then: true "
                           "when that way was not free, false when it drove it and failed",
                           false),
                      MarkerDetail(), Guide(), Escape(), EscapeWay(), EscapeTry(), EscapeResult()});
}

// What the app shows of the reasons of the dock camera, by name; the same for every platform and dock_guide.
UserTexts MarkerTexts(const std::string& code) {
  static const std::map<std::string, UserTexts> texts = {
      {"MARKER_UNAVAILABLE",
       {{"de",
         {"Dock-Kamera misst nicht", "Die Kamera zum Dock kann den Marker gerade nicht messen.",
          "Prüfe die Kamera und ihre Einrichtung; das Detail nennt den Grund."}},
        {"en",
         {"Dock camera not measuring", "The dock camera cannot measure the marker right now.",
          "Check the camera and its setup; the detail names the cause."}}}},
      {"MARKER_NOT_SEEN",
       {{"de",
         {"Marker nicht gefunden",
          "Die Kamera läuft, sieht den Marker am Dock aber nicht. Der Mäher dockt dann nicht nach der Position an.",
          "Mach den Marker frei und säubere ihn. Prüfe bei Dunkelheit, ob das Dock Strom hat und die Beleuchtung des "
          "Markers an ist. Prüfe auch, ob das Dock am aufgenommenen Platz steht."}},
        {"en",
         {"Marker not found",
          "The camera is running but does not see the marker of the dock. The mower does not dock by its position "
          "then.",
          "Clear and clean the marker; in the dark check that the dock has power and the marker light is on; check "
          "that the dock stands where it was recorded."}}}},
      {"MARKER_LOST",
       {{"de",
         {"Marker verloren",
          "Der Marker am Dock war beim Einfahren zu lange nicht zu sehen. Der Mäher hat angehalten und den Versuch "
          "beendet.",
          "Mach die Sicht zwischen Mäher und Dock frei."}},
        {"en",
         {"Marker lost",
          "The marker of the dock was out of sight for too long on the way in. The mower stopped and ended the "
          "attempt.",
          "Clear the view between the mower and the dock."}}}},
      {"MARKER_MISMATCH",
       {{"de",
         {"Marker passt nicht zur Karte",
          "Der Marker steht nicht dort, wo das Dock in der Karte aufgenommen ist. Der Mäher dockt dann weder nach der "
          "Kamera noch nach der Position an.",
          "Nimm das Dock mit genauer Position (RTK fixed) neu auf. Hilft das nicht, prüfe die Kalibrierung der "
          "Kamera."}},
        {"en",
         {"Marker does not match the map",
          "The marker is not where the dock was recorded in the map. The mower then docks neither by camera nor by its "
          "position.",
          "Record the dock again, with an exact position (RTK fixed). If that doesn't help, check the calibration of "
          "the camera."}}}},
  };
  return texts.at(code);
}

Field Object(std::string name, std::string text, std::vector<Field> fields, bool required = false) {
  return {std::move(name), Type::kObject, "", required, std::move(text), {}, false, std::move(fields), ""};
}

Field Nullable(Field field) {
  field.nullable = true;
  return field;
}

struct ReasonText {
  std::string text;
  std::vector<Field> fields;
  UserTexts texts = {};
};

// What each reason means and the fields it brings, the same in every event that carries it.
const std::map<std::string, ReasonText>& ReasonTexts() {
  static const std::map<std::string, ReasonText> texts = {
      {"ABORT",
       {"The blade was taken back by mowing.abort",
        {},
        {{"de",
          {"Messer aus: Beenden",
           "Beenden, etwa aus Home Assistant, hat das Messer ausgeschaltet. Der Mäher bleibt im Handmähen.",
           "Schalte zum Weitermähen das Messer wieder ein."}},
         {"en",
          {"Blade off: end",
           "End, for example from Home Assistant, switched the blade off. The mower stays in manual mowing.",
           "Switch the blade on again to go on mowing."}}}}},
      {"ALIVE_TIMEOUT",
       {"No sign of the app within the lease of the blade",
        {},
        {{"de",
          {"Verbindung zur App verloren",
           "Der Mäher hat 2 Sekunden lang nichts von der App gehört und das Messer ausgeschaltet.",
           "Prüfe die Verbindung und schalte das Messer wieder ein."}},
         {"en",
          {"Connection to the app lost",
           "The mower heard nothing from the app for 2 seconds and switched the blade off.",
           "Check the connection and switch the blade on again."}}}}},
      {"ALREADY_THERE", {"The mower is there already", {}}},
      {"ARMING_FAILED",
       {"The broker or the OS did not come back after the login was armed: the login is open again", {}}},
      {"AUTH_ARMED", {"The login is armed already", {}}},
      {"AUTH_CONFIRM_NEEDED",
       {"The login has a password: this call goes only in the box of a fresh confirmation (auth.confirmed)", {}}},
      {"AUTH_EXPIRED", {"The proof, the confirmation or the account is unknown, used or its time is up", {}}},
      {"AUTH_FAILED", {"The password was wrong; it counts for the throttle", {}}},
      {"AUTH_FULL", {"All accounts are taken: one has to go first (m2 and devices in data)", {}}},
      {"AUTH_NOT_ARMED", {"The login is open: it has to be armed first", {}}},
      {"AUTH_NOT_AT_REST", {"Only while the mower is at rest: idle or MowBite OS off", {}}},
      {"AUTH_NOT_SET", {"The login has no password yet", {}}},
      {"AUTH_NOT_YOURS",
       {"The window at the mower belongs to the device that asked for it: the secret sent does not fit its commit",
        {}}},
      {"AUTH_NO_WINDOW", {"Only while the window opened by a press at the mower is open", {}}},
      {"AUTH_QUIET_HOURS",
       {"Sent by hosts before api 92; since then a request in the quiet time is taken and the mower does not beep for "
        "it",
        {}}},
      {"AUTH_REPLAY", {"The number of the confirmed call is not higher than the one before", {}}},
      {"AUTH_REQUEST_CONFLICT",
       {"Two devices asked for the window at the same time: both requests lapsed, and for 2 min no new one is taken",
        {}}},
      {"AUTH_THROTTLED",
       {"Too many tries: the next is taken from retry_at on", {Integer("retry_at", "s", "Unix time", true)}}},
      {"APP_API_BREAK",
       {"The app of the bundle was built for another break of the interface than the OS installed",
        {},
        {{"de",
          {"App passt nicht",
           "Diese Version der App ist für eine andere Bruchstufe der Schnittstelle gebaut als das installierte "
           "MowBite OS und wird nicht verwendet.",
           "Installiere eine Version der App, die zu diesem MowBite OS passt, oder aktualisiere MowBite OS."}},
         {"en",
          {"App doesn't match",
           "This version of the app was built for another break of the interface than the MowBite OS that is "
           "installed and is not used.",
           "Install a version of the app that matches this MowBite OS, or update MowBite OS."}}}}},
      {"APP_TOO_OLD",
       {"The app of the bundle is too old for the OS that is installed",
        {},
        {{"de",
          {"App zu alt",
           "Diese Version der App ist zu alt für das installierte MowBite OS und wird nicht verwendet.",
           "Installiere eine neuere Version der App."}},
         {"en",
          {"App too old",
           "This version of the app is too old for the MowBite OS that is installed and is not used.",
           "Install a newer version of the app."}}}}},
      {"APPROACH_FAILED", {"No way to the start of the next path while mowing", {}}},
      {"APPROACH_OUTSIDE",
       {"The point in front of the docking station lies outside of the areas the mower may drive in",
        {},
        {{"de",
          {"Anfahrt außerhalb der Flächen",
           "Der Punkt vor dem Dock, von dem aus der Mäher andockt, liegt außerhalb der befahrbaren Flächen. So findet "
           "er keinen Weg zum Dock.",
           "Nimm die Mähfläche oder eine Navigationsfläche bis an das Dock und um es herum auf."}},
         {"en",
          {"Approach outside the areas",
           "The point in front of the dock, from which the mower docks, lies outside of the drivable areas. It finds "
           "no way to the dock like that.",
           "Record the mowing area or a navigation area up to and around the dock."}}}}},
      {"BLADE_HELD",
       {"The blade is on already, kept alive by the one who switched it on",
        {},
        {{"de",
          {"Messer läuft schon",
           "Das Messer wurde schon eingeschaltet. Nur das Gerät, das es eingeschaltet hat, hält es am Laufen.",
           "Schalte das Messer erst aus und dann hier wieder ein."}},
         {"en",
          {"Blade already on",
           "The blade is on already. Only the device that switched it on keeps it running.",
           "Switch the blade off first, then switch it on here."}}}}},
      {"BLADE_NOT_ALLOWED",
       {"The blade may not turn now",
        {Text("cause", "What keeps it off", true,
               {"emergency", "telemetry", "dock_contact", "safety_measurement", "mow_with_blade", "not_released"})},
        {{"de",
          {"Messer gesperrt",
           "Das Messer darf gerade nicht laufen: Notaus, keine Verbindung zur Platine, im Dock, keine "
           "Sicherheitsmessung, Mähen mit Messer aus oder das Messer bei der Einrichtung nicht freigegeben.",
           "Behebe den Grund und schalte das Messer dann wieder ein."}},
         {"en",
          {"Blade blocked",
           "The blade may not turn right now: emergency, no connection to the board, on the dock, no safety "
           "measurement, mowing with the blade off, or the blade not released in the setup.",
           "Fix the cause, then switch the blade on again."}}}}},
      {"BLADE_TOKEN_EXPIRED",
       {"The blade went off meanwhile: its token holds no more",
        {},
        {{"de",
          {"Messer ist aus",
           "Das Messer wurde inzwischen ausgeschaltet.",
           "Schalte das Messer bei Bedarf wieder ein."}},
         {"en",
          {"Blade is off",
           "The blade was switched off meanwhile.",
           "Switch the blade on again if wanted."}}}}},
      {"IDLE_TIMEOUT",
       {"No drive command for 30 s while the blade ran",
        {},
        {{"de",
          {"30 Sekunden nicht gefahren",
           "Der Mäher stand 30 Sekunden ohne Fahrbefehl. Das Messer wurde ausgeschaltet.",
           "Schalte zum Weitermähen das Messer wieder ein."}},
         {"en",
          {"30 seconds without driving",
           "The mower stood for 30 seconds without a drive command. The blade was switched off.",
           "Switch the blade on again to go on mowing."}}}}},
      {"MARKER_UNAVAILABLE", {"The dock camera cannot measure the marker", {}, MarkerTexts("MARKER_UNAVAILABLE")}},
      {"NOT_MANUAL",
       {"Not in manual mowing",
        {},
        {{"de",
          {"Nicht im Handmähen",
           "Der Mäher ist nicht im Handmähen.",
           "Starte erst das Handmähen."}},
         {"en",
          {"Not in manual mowing",
           "The mower is not in manual mowing.",
           "Start manual mowing first."}}}}},
      {"NOT_OFFERED",
       {"This mower does not offer it",
        {},
        {{"de",
          {"Nicht verfügbar",
           "Dieser Mäher bietet das nicht an.",
           "Nichts zu tun."}},
         {"en",
          {"Not available",
           "This mower doesn't offer it.",
           "Nothing to do."}}}}},
      {"PAUSE",
       {"The blade was taken back by mowing.pause",
        {},
        {{"de",
          {"Messer aus: Pause",
           "Pause, am Mäher, in der App oder aus Home Assistant, hat das Messer ausgeschaltet. Der Mäher bleibt im "
           "Handmähen.",
           "Schalte zum Weitermähen das Messer wieder ein."}},
         {"en",
          {"Blade off: pause",
           "Pause, at the mower, in the app or from Home Assistant, switched the blade off. The mower stays in manual "
           "mowing.",
           "Switch the blade on again to go on mowing."}}}}},
      {"REFUSED",
       {"The driver refused the blade or reported a fault of its motor",
        {},
        {{"de",
          {"Messer abgelehnt",
           "Die Platine hat das Messer abgelehnt oder einen Fehler des Messermotors gemeldet.",
           "Drück STOP am Mäher und warte, bis das Messer komplett stillsteht. Prüfe erst dann, ob es sich frei "
           "drehen lässt, setz den Notaus zurück und schalte das Messer wieder ein. Klappt es weiterhin nicht, sichere "
           "das Protokoll."}},
         {"en",
          {"Blade refused",
           "The board refused the blade or reported a fault of the blade motor.",
           "Press STOP at the mower and wait until the blade has stopped completely. Only then check that it turns "
           "freely, reset the emergency and switch the blade on again. If it still does not work, save the log."}}}}},
      {"REQUESTED",
       {"Switched off on request",
        {},
        {{"de",
          {"Messer ausgeschaltet",
           "Das Messer wurde ausgeschaltet.",
           "Nichts zu tun."}},
         {"en",
          {"Blade switched off",
           "The blade was switched off.",
           "Nothing to do."}}}}},
      {"STATE",
       {"The mower left manual mowing",
        {},
        {{"de",
          {"Handmähen verlassen",
           "Der Mäher hat das Handmähen verlassen, das Messer ist aus.",
           "Nichts zu tun."}},
         {"en",
          {"Left manual mowing",
           "The mower left manual mowing, the blade is off.",
           "Nothing to do."}}}}},
      {"STOP",
       {"Manual mowing ended",
        {},
        {{"de",
          {"Handmähen beendet",
           "Das Handmähen wurde beendet, das Messer ist aus.",
           "Nichts zu tun."}},
         {"en",
          {"Manual mowing ended",
           "Manual mowing was ended, the blade is off.",
           "Nothing to do."}}}}},
      {"TELEMETRY",
       {"No telemetry from the driver",
        {},
        {{"de",
          {"Keine Verbindung zur Platine",
           "Die Platine des Mähers meldet sich nicht. Das Messer wurde ausgeschaltet.",
           "Warte, bis sie sich wieder meldet. Bleibt sie stumm, starte MowBite OS neu."}},
         {"en",
          {"No connection to the board",
           "The board of the mower isn't reporting. The blade was switched off.",
           "Wait until it reports again. If it stays silent, restart MowBite OS."}}}}},
      {"TEST",
       {"Docking test by camera",
        {},
        {{"de", {"Andocktest per Kamera", "", ""}}, {"en", {"Docking test by camera", "", ""}}}}},
      {"CLEARED",
       {"The alarm was cleared",
        {},
        {{"de", {"Alarm beendet", "Der Alarm wurde aufgehoben.", ""}},
         {"en", {"Alarm cleared", "The alarm was cleared.", ""}}}}},
      {"FAR_FROM_DOCK",
       {"The mower is far from the docking station",
        {Distance(), Limit("m")},
        {{"de",
          {"Weit weg vom Dock",
           "Der Mäher wurde bewegt und ist jetzt mehr als 30 m vom Dock entfernt. Er wurde vielleicht weggetragen.",
           "Suche den Mäher. Steht er wieder an seinem Platz, hebe den Alarm auf."}},
         {"en",
          {"Far from the dock",
           "The mower was moved and is now more than 30 m from the dock. It may have been carried off.",
           "Look for the mower. Once it is back in its place, clear the alarm."}}}}},
      {"LEFT_DOCK",
       {"The mower left the docking station without a command",
        {Distance(), Limit("m")},
        {{"de",
          {"Aus dem Dock genommen",
           "Der Mäher hat das Dock verlassen, ohne dass er losfahren sollte, und steht mehr als 1 m von seinem Platz "
           "entfernt.",
           "Sieh nach, wo der Mäher ist. Ist alles in Ordnung, hebe den Alarm auf."}},
         {"en",
          {"Taken off the dock",
           "The mower left the dock without being told to set off and stands more than 1 m from its place.",
           "Check where the mower is. If all is well, clear the alarm."}}}}},
      {"LIFTED",
       {"The mower was lifted on the docking station",
        {},
        {{"de",
          {"Angehoben",
           "Der Mäher wurde im Dock angehoben.",
           "Sieh nach, wo der Mäher ist. Ist alles in Ordnung, hebe den Alarm auf."}},
         {"en",
          {"Lifted",
           "The mower was lifted at the dock.",
           "Check where the mower is. If all is well, clear the alarm."}}}}},
      {"OUTSIDE_AREAS",
       {"The mower is outside of the drivable areas",
        {Distance(), Limit("m")},
        {{"de",
          {"Außerhalb der Flächen",
           "Der Mäher wurde bewegt und steht jetzt mehr als 2 m außerhalb der befahrbaren Flächen. Er wurde "
           "vielleicht weggetragen.",
           "Suche den Mäher. Steht er wieder an seinem Platz, hebe den Alarm auf."}},
         {"en",
          {"Outside the areas",
           "The mower was moved and now stands more than 2 m outside of the drivable areas. It may have been "
           "carried off.",
           "Look for the mower. Once it is back in its place, clear the alarm."}}}}},
      {"BAD_BUNDLE",
       {"The update file is damaged or not what its origin names",
        {},
        {{"de",
          {"Update-Datei fehlerhaft",
           "Die Update-Datei ist beschädigt oder nicht die, die ihre Quelle nennt.",
           "Lade die Datei neu und lege sie noch einmal in den Eingang."}},
         {"en",
          {"Update file damaged",
           "The update file is damaged or not the one its source names.",
           "Load the file again and put it into the inbox once more."}}}}},
      {"BAD_ORIGIN",
       {"The update does not come from a configured origin, or its index is not validly signed",
        {},
        {{"de",
          {"Herkunft ungültig",
           "Das Update kommt nicht aus einer eingerichteten Quelle, oder deren Verzeichnis ist nicht gültig signiert.",
           "Prüfe die Quelle und lade das Update von dort neu."}},
         {"en",
          {"Source not valid",
           "The update does not come from a configured source, or its index is not validly signed.",
           "Check the source and load the update from there again."}}}}},
      {"BAD_SIGNATURE",
       {"The update is not signed by a known key",
        {},
        {{"de",
          {"Signatur ungültig",
           "Das Update ist nicht mit einem bekannten Schlüssel signiert und wird nicht installiert.",
           "Verwende nur Updates aus der Quelle von MowBite OS."}},
         {"en",
          {"Signature not valid",
           "The update is not signed with a known key and is not installed.",
           "Use only updates from the source of MowBite OS."}}}}},
      {"BASE_TOO_OLD",
       {"The update needs a newer base system of the mower",
        {},
        {{"de",
          {"Grundsystem zu alt",
           "Dieses Update braucht ein neueres Grundsystem des Mähers und wird nicht von selbst installiert.",
           "Erneuere zuerst das Grundsystem des Mähers und installiere dann das Update."}},
         {"en",
          {"Base system too old",
           "This update needs a newer base system of the mower and is not installed automatically.",
           "Renew the base system of the mower first, then install the update."}}}}},
      {"BATTERY_CRITICAL",
       {"The battery voltage is critically low",
        {Number("battery_voltage", "V", "Voltage of the battery"), Limit("V")}}},
      {"BATTERY_HOT", {"The battery is too hot", {Temperature(), Limit("°C")}}},
      {"BATTERY_LOW",
       {"The battery is too low",
        {Number("battery_voltage", "V", "Voltage of the battery"),
         Integer("battery_percentage", "%", "Charge of the battery"), Limit("V")}}},
      {"BELOW_DEFAULT", {"A dimension of the body is now below the value of the platform: check the measurement", {}}},
      {"BLADE_NOT_RELEASED",
       {"mow_with_blade is set and the driver does not let the blade turn (hw/capabilities blade_allowed false, or "
        "not received yet)",
        {},
        {{"de", {"Messer nicht freigegeben",
                 "Das Mähen startet nicht, weil das Messer an diesem Mäher noch nicht freigegeben ist.",
                 "Schließe in der Einrichtung den Schritt Messer ab."}},
         {"en", {"Blade not released", "Mowing doesn't start because the blade isn't released on this mower yet.",
                 "Finish the blade step of the setup."}}}}},
      {"BLADE_REFUSED", {"The driver refused to start the blade", {}}},
      {"BLADE_RUNNING",
       {"The blade runs, and this camera does not stream next to it",
        {},
        {{"de", {"Messer läuft", "Diese Kamera zeigt kein Bild, solange das Messer läuft.",
                 "Warte, bis das Messer steht."}},
         {"en", {"Blade running", "This camera shows no picture while the blade runs.",
                 "Wait until the blade has stopped."}}}}},
      {"BLADE_SPINUP_FAILED", {"The blade did not come up to speed", {}}},
      {"BLOCKED",
       {"The automatic update skips this revision; available.blocked says why",
        {},
        {{"de",
          {"Übersprungen",
           "Das automatische Update installiert diese Version nicht: Sie ist vorher gescheitert, wurde rückgängig "
           "gemacht oder passt nicht zu diesem Mäher.",
           "Installiere sie bei Bedarf von Hand."}},
         {"en",
          {"Skipped",
           "The automatic update does not install this version: it failed before, was rolled back or doesn't fit this "
           "mower.",
           "Install it by hand if you want it."}}}}},
      {"BODY_OUT",
       {"The mower would stick out past the edges of the area on its plan",
        {},
        {{"de",
          {"Fläche zu eng",
           "Auf dem Plan dieser Fläche würde der Mäher über ihre Ränder hinausragen. Die Fläche wurde übersprungen.",
           "Nimm die Fläche größer auf oder prüfe die Einstellungen des Planers."}},
         {"en",
          {"Area too narrow",
           "On the plan of this area the mower would stick out past its edges. The area was skipped.",
           "Record the area larger or check the settings of the planner."}}}}},
      {"BUSY", {"The mower is busy with something else", {Text("state", "What it is busy with")}}},
      {"CALIBRATION_MISSING", {"The calibration program is not running or gave no sign", {Seconds(), Limit("s")}}},
      {"CAMERA_BUSY",
       {"Two viewers watch already, over all cameras together",
        {},
        {{"de",
          {"Kamera belegt", "Schon zwei Geräte sehen ein Kamerabild an, mehr sind gleichzeitig nicht möglich.",
           "Schließe das Bild auf einem anderen Gerät und versuche es noch einmal."}},
         {"en",
          {"Camera busy", "Two devices are already watching a camera, more is not possible at once.",
           "Close the picture on another device, then try again."}}}}},
      {"CANCELED", {"The drive was canceled", {}}},
      {"CHANGED",
       {"The area or path is another one than the client saw: nothing was skipped",
        {Integer("area", "", "current_area now"), Integer("path", "", "current_path now")}}},
      {"CHECKSUM",
       {"The file that came has another sha256 than the one given",
        {},
        {{"de",
          {"Prüfsumme falsch", "Die angekommene Datei passt nicht zu ihrer Prüfsumme, unterwegs ging etwas verloren.",
           "Lade die Datei noch einmal hoch."}},
         {"en",
          {"Checksum mismatch", "The file that arrived does not match its checksum, something got lost on the way.",
           "Upload the file again."}}}}},
      {"CORRELATION_DATA",
       {"The correlation data of the request is longer than 1024 bytes: nothing was done",
        {Limit("bytes")}}},
      {"CRASH_LOOP",
       {"MowBite OS crashed several times and stays off",
        {Integer("restarts", "", "Crashes since its last stable run"),
         Integer("last_crash", "unix s", "The last crash")},
        {{"de",
          {"MowBite OS bleibt aus",
           "MowBite OS ist mehrmals abgestürzt und bleibt aus.",
           "Starte MowBite OS neu oder geh zur vorigen Version zurück."}},
         {"en",
          {"MowBite OS stays off",
           "MowBite OS crashed several times and stays off.",
           "Restart it or go back to the version before."}}}}},
      {"CLOCK_UNSAFE",
       {"The clock of the mower is not safe: a plan of the schedule does not start",
        {Text("clock_reason", "Why the clock is not safe, as time/clock tells it")},
        {{"de",
          {"Uhrzeit unsicher",
           "Die Uhrzeit des Mähers ist nicht bestätigt. Ein Plan des Zeitplans startet dann nicht.",
           "Warte, bis der Mäher GPS und Netz hat. Bleibt es dabei, prüfe die Uhrzeit in den Einstellungen."}},
         {"en",
          {"Clock not safe",
           "The clock of the mower isn't confirmed. A plan of the schedule doesn't start then.",
           "Wait until the mower has GPS and network. If it stays so, check the time in the settings."}}}}},
      {"CROSS_TRACK", {"The mower got too far off its path", {}}},
      {"DARK",
       {"The sun has set",
        {Number("sun_elevation", "deg", "Height of the sun over the horizon at the garden"), Limit("deg")}}},
      {"COVERED", {"The lens of the sensor is covered or dirty", {}}},
      {"DATA_DIR_LOCKED",
       {"Another MowBite OS holds the data, this one does not start",
        {},
        {{"de",
          {"Daten belegt",
           "Ein anderes MowBite OS hält die Daten des Mähers, deshalb startet dieses nicht.",
           "Beende das andere MowBite OS und starte dieses dann neu."}},
         {"en",
          {"Data in use",
           "Another MowBite OS holds the data of the mower, this one does not start.",
           "End the other MowBite OS, then restart."}}}}},
      {"DATA_ROLLBACK",
       {"The data went back to an older backup whose map is not the one of now: nothing mows by itself until the user "
        "confirms the map (data.rollback.confirm)",
        {Integer("backup_of", "unix s", "When the backup that came back was made")},
        {{"de",
          {"Karte bestätigen",
           "MowBite OS hat seine Daten auf eine ältere Sicherung zurückgesetzt. Die Karte ist die von damals, "
           "Änderungen seit dem Update fehlen. Bis zur Bestätigung mäht der Mäher nicht von selbst.",
           "Prüfe die Karte und die Flächen, passe sie bei Bedarf an und bestätige dann."}},
         {"en",
          {"Confirm the map",
           "MowBite OS took its data back to an older backup. The map is the one of then, changes since the update "
           "are missing. Until it is confirmed the mower doesn't mow by itself.",
           "Check the map and the areas, change them if needed, then confirm."}}}}},
      {"DATA_ERROR",
       {"The data of MowBite OS cannot be read or prepared, it does not start",
        {},
        {{"de",
          {"Datenfehler",
           "MowBite OS kann seine Daten nicht lesen oder vorbereiten und startet nicht.",
           "Starte MowBite OS neu. Hilft das nicht, geh zur vorigen Version zurück und sichere das Protokoll für eine "
           "Meldung."}},
         {"en",
          {"Data error",
           "MowBite OS cannot read or prepare its data and does not start.",
           "Restart. If that does not help, go back to the version before and keep the log for a report."}}}}},
      {"DATA_NO_SPACE",
       {"No space for the backup of the data before the start, it does not start",
        {},
        {{"de",
          {"Kein Platz für die Sicherung",
           "Vor dem Start sichert MowBite OS seine Daten, dafür ist auf dem Mäher nicht genug Platz.",
           "Sichere das Protokoll für eine Meldung; der Speicher des Mähers muss von Hand aufgeräumt werden."}},
         {"en",
          {"No space for the backup",
           "Before it starts MowBite OS backs up its data, and the mower doesn't have enough space for that.",
           "Keep the log for a report; the storage of the mower has to be cleaned up by hand."}}}}},
      {"DDS_PROFILE",
       {"The profile the parts of the OS talk with is missing, it does not start",
        {},
        {{"de",
          {"Netzprofil fehlt",
           "Das Profil, mit dem die Teile von MowBite OS miteinander sprechen, fehlt oder ist nicht lesbar.",
           "Geh zur vorigen Version zurück oder installiere MowBite OS neu."}},
         {"en",
          {"Network profile missing",
           "The profile the parts of MowBite OS use to talk to each other is missing or unreadable.",
           "Go back to the version before or install MowBite OS again."}}}}},
      {"DOCK_CONTACT", {"Contact with the docking station while mowing", {}}},
      {"DOCK_TOO_CLOSE", {"The two points of the docking station are too close together", {Distance(), Limit("m")}}},
      {"DOCK_UNREACHABLE",
       {"The docking station is outside of the areas the mower may drive in", {Distance()}}},
      {"DONE", {"The drive arrived", {}}},
      {"DRIVER_MISSING", {"The driver of the platform does not answer or reports no status", {}}},
      {"EMERGENCY", {"An emergency stops the mower", {}}},
      {"FAILED", {"It did not work", {Text("detail", "What went wrong, a few English words", true)}}},
      {"FOLLOWER_MISSING", {"The path follower does not answer", {Seconds(), Limit("s")}}},
      {"FOLLOWER_REFUSED", {"The path follower refused the path", {}}},
      {"FOREIGN_HOST", {"Another host talks to the board", {}}},
      {"GAP", {"Back on GPS after a gap", {Distance()}}},
      {"GNSS_RATE",
       {"The GNSS reports too seldom", {Number("rate", "1/s", "How often it reports"), Limit("1/s")}}},
      {"GYRO_OFFSET", {"The gyro does not read zero while the mower stands", {}}},
      {"GYRO_SIGN", {"The gyro turns the other way than the wheels", {}}},
      {"HEADING", {"The heading is not good enough", {}}},
      {"HOLD",
       {"An update holds the mower: nothing starts until it is done",
        {Integer("until", "unix s", "When the hold of the logic ends; none for the hold of the driver")}}},
      {"IMU_GRAVITY",
       {"The IMU does not measure gravity as it should",
        {Number("gravity", "m/s2", "The gravity it measures"), Number("tilt", "deg", "The tilt it measures")}}},
      {"INTERNAL",
       {"An error in the updater",
        {},
        {{"de",
          {"Fehler im Updater",
           "Im Updater von MowBite OS ist ein Fehler aufgetreten.",
           "Versuche es erneut. Hilft das nicht, sichere das Protokoll für eine Meldung."}},
         {"en",
          {"Error in the updater",
           "An error happened in the updater of MowBite OS.",
           "Try again. If that does not help, keep the log for a report."}}}}},
      {"INTERRUPTED",
       {"The switch to this revision was cut off twice",
        {},
        {{"de",
          {"Update unterbrochen",
           "Das Umschalten auf diese Version wurde zweimal unterbrochen, etwa durch einen Stromausfall. Der Mäher ist "
           "wieder bei der vorigen Version.",
           "Sorge für eine sichere Stromversorgung und starte das Update noch einmal von Hand."}},
         {"en",
          {"Update interrupted",
           "The switch to this version was interrupted twice, e.g. by a power failure. The mower is back on the "
           "version before.",
           "Make sure the power stays on and start the update again by hand."}}}}},
      {"INVALID", {"The path or the request was not valid", {}}},
      {"JOB_OPEN",
       {"A mowing job is unfinished; the planner waits for its end unless reset_jobs",
        {},
        {{"de",
          {"Auftrag offen",
           "Das Update des Planers wartet, bis der begonnene Mähauftrag fertig oder zurückgesetzt ist.",
           "Mähe den Auftrag zu Ende oder setze ihn zurück, oder starte das Update mit Zurücksetzen der Aufträge."}},
         {"en",
          {"Job open",
           "The planner update waits until the started mowing job is finished or reset.",
           "Finish or reset the job, or start the update with resetting the jobs."}}}}},
      {"KERNEL_CRASH",
       {"The kernel of the mower crashed; it holds the mower in every state",
        {},
        {{"de",
          {"Kernel-Absturz",
           "Das Betriebssystem des Mähers ist abgestürzt und neu gestartet. Der Mäher fährt und mäht nicht, bis er "
           "freigegeben wird, egal was er vorher getan hat.",
           "Sieh dir den Mäher und seine Umgebung an und setze dann den Notaus zurück. Kommt es öfter vor, sichere die "
           "Protokolle für eine Meldung."}},
         {"en",
          {"Kernel crash",
           "The operating system of the mower crashed and started again. The mower does not drive or mow until it "
           "is released, whatever it did before.",
           "Look at the mower and around it, then reset the emergency. If it happens again, keep the logs for a "
           "report."}}}}},
      {"LATCH_CHANGED",
       {"Another reason latched after STOP was pressed: the driver kept the emergency",
        {},
        {{"de",
          {"Neuer Notaus-Grund", "Nach dem Drücken von STOP kam ein neuer Notaus-Grund dazu, der Notaus bleibt.",
           "Prüfe den Mäher und löse den Notaus noch einmal."}},
         {"en",
          {"New emergency reason", "Another emergency reason came up after STOP was pressed, the emergency stays.",
           "Check the mower and release again."}}}}},
      {"LEARNING",
       {"The driver learns its inputs: only a start without it ends the emergency INPUTS_LEARNING",
        {},
        {{"de",
          {"Eingänge werden zugeordnet", "Der Notaus bleibt, solange der Mäher seine Eingänge zuordnet.",
           "Schließe die Zuordnung in der Einrichtung ab oder brich sie ab."}},
         {"en",
          {"Inputs are being assigned", "The emergency stays while the mower assigns its inputs.",
           "Finish or stop the assignment in the setup."}}}}},
      {"LEFT_LANE", {"The mower left its lane", {}}},
      {"LIBRARY_MISSING",
       {"A library the update needs is missing on the mower",
        {},
        {{"de",
          {"Bibliothek fehlt",
           "Dem Update fehlt auf dem Mäher eine Bibliothek, die es braucht.",
           "Wähle ein Update, das zu diesem Mäher passt, oder erneuere das Grundsystem."}},
         {"en",
          {"Library missing",
           "A library the update needs is missing on the mower.",
           "Choose an update that fits this mower, or renew the base system."}}}}},
      {"LOCKED_AFTER_CRASH",
       {"The camera stays off after a kernel crash while it ran, until its lock on the mower is removed",
        {},
        {{"de",
          {"Kamera gesperrt",
           "Das Betriebssystem des Mähers ist abgestürzt, während diese Kamera lief. Sie bleibt aus, bis die Sperre "
           "auf dem Mäher gelöscht ist.",
           "Sichere das Protokoll für eine Meldung. Entsperre die Kamera in der App erst, wenn klar ist, dass der "
           "Absturz nicht von ihr kam."}},
         {"en",
          {"Camera locked",
           "The operating system of the mower crashed while this camera ran. It stays off until the lock on the "
           "mower is deleted.",
           "Keep the log for a report. Unlock it in the app only once it is clear the crash didn't come from the "
           "camera."}}}}},
      {"MANUAL", {"By the user", {}}},
      {"MAP_CHANGED", {"The mowing areas changed while mowing; continue plans anew", {}}},
      {"MAP_MISMATCH",
       {"The map does not fit the datum in use",
        {Text("datum_state", "unbound when the map has no recorded datum", false, {"unbound"})}}},
      {"MAP_UNKNOWN", {"The datum of the GNSS is not known yet", {}}},
      {"MAP_UNREADABLE", {"The map cannot be read", {}}},
      {"MOTOR_HOT", {"The blade motor is too hot", {Temperature(), Limit("°C")}}},
      {"NODE_STALLED",
       {"The watch ended MowBite OS: a node gave no sign within its limit or did not start (stalled in "
        "UNEXPECTED_RESTART names it); it holds the mower after a state other than IDLE",
        {},
        {{"de",
          {"MowBite OS hing",
           "Ein Teil von MowBite OS hat nicht mehr reagiert, deshalb wurde MowBite OS beendet und neu gestartet. Lief "
           "gerade eine Arbeit, wartet der Mäher auf die Freigabe; im Leerlauf geht es von selbst weiter.",
           "Sieh dir den Mäher und seine Umgebung an und setze dann den Notaus zurück. Kommt es öfter vor, sichere das "
           "Protokoll für eine Meldung; das Ereignis nennt den Teil, der hing."}},
         {"en",
          {"MowBite OS hung",
           "A part of MowBite OS stopped responding, so MowBite OS was ended and started again. If it was working, "
           "the mower waits for a release; in IDLE it goes on by itself.",
           "Look at the mower and around it, then reset the emergency. If it happens again, keep the log for a "
           "report; the event names the part that hung."}}}}},
      {"NOT_ALLOWED", {"Outside of the areas the mower may drive in", {}}},
      {"ALARM", {"The alarm of a moved or taken mower stands; alarm.clear ends it", {}}},
      {"BACK", {"The MowBite Updater took openmower.back and switches back to OpenMower", {}}},
      {"ESIM_FAILED", {"The eSIM refused a step of host.esim_*, or it failed", {}}},
      {"MODEM_FAILED", {"The modem did not answer, or not as expected", {}}},
      {"NOT_FOUND", {"No eSIM profile with that ICCID", {}}},
      {"NO_TRIAL_KERNEL", {"recovery carries no kernel the installer wrote for a trial start", {}}},
      {"PROTECTED", {"The profile of the maker (class provisioning) cannot be deleted", {}}},
      {"BLADE_ON", {"The blade runs, or it is not known to stand still", {}}},
      {"SWITCHING", {"A switch between MowBite OS and OpenMower is on its way already", {}}},
      {"UPDATER", {"The MowBite Updater does not answer, offers no way back or did not take the switch", {}}},
      {"NOT_AT_REST", {"The mower is not at rest: it works, is driven or calibrated, or its blade runs", {}}},
      {"NOT_DOCKED",
       {"The mower is not on the docking station: a plan of the schedule starts only from there",
        {},
        {{"de",
          {"Nicht im Dock",
           "Der Mäher steht nicht im Dock. Ein Plan des Zeitplans startet nur von dort.",
           "Schicke den Mäher ins Dock."}},
         {"en",
          {"Not docked",
           "The mower isn't on the dock. A plan of the schedule starts only from there.",
           "Send the mower to the dock."}}}}},
      {"NOT_LOCKED", {"There is no lock to delete", {}}},
      {"NOT_MOVING", {"The mower does not move", {}}},
      {"NOT_MP3",
       {"The file is no MP3 the mower can play",
        {},
        {{"de", {"Keine MP3", "Die Datei ist keine MP3, die der Mäher abspielen kann.", "Wähle eine MP3-Datei."}},
         {"en", {"Not an MP3", "The file is not an MP3 the mower can play.", "Choose an MP3 file."}}}}},
      {"NOT_READY", {"Not ready yet", {}}},
      {"NOT_SET_UP",
       {"Something the camera needs is not set up on the mower: a model, an encoder or the stream server",
        {},
        {{"de",
          {"Kamera nicht eingerichtet",
           "Auf dem Mäher fehlt etwas, das diese Kamera braucht, zum Beispiel ein Modell oder der Dienst für das "
           "Livebild.",
           "Richte die Kamera nach der Anleitung ein."}},
         {"en",
          {"Camera not set up",
           "Something this camera needs is missing on the mower, for example a model or the service for the live "
           "picture.",
           "Set the camera up as the guide says."}}}}},
      {"NOT_STANDING", {"The mower moves while it should stand", {}}},
      {"NOT_TURNING", {"The mower does not turn", {}}},
      {"NOT_UPDATING",
       {"No update runs that could be stopped",
        {},
        {{"de",
          {"Kein Update läuft",
           "Gerade läuft kein Update, das abgebrochen werden könnte.",
           "Nichts zu tun."}},
         {"en",
          {"No update running",
           "No update is running that could be stopped.",
           "Nothing to do."}}}}},
      {"NO_ANSWER", {"No answer in time", {}}},
      {"NO_HOLD",
       {"MowBite OS did not hold the mower for the update",
        {},
        {{"de",
          {"Mäher nicht angehalten",
           "MowBite OS konnte den Mäher für das Update nicht anhalten, etwa weil gerade etwas startet.",
           "Nichts zu tun, das Update versucht es von selbst weiter."}},
         {"en",
          {"Mower not paused",
           "MowBite OS couldn't pause the mower for the update, e.g. because something is starting.",
           "Nothing to do, the update keeps trying automatically."}}}}},
      {"NO_NEWER",
       {"No newer revision was found",
        {},
        {{"de",
          {"Aktuell",
           "MowBite OS ist aktuell.",
           "Nichts zu tun."}},
         {"en",
          {"Up to date",
           "MowBite OS is up to date.",
           "Nothing to do."}}}}},
      {"NO_PREVIOUS",
       {"There is no earlier installation to go back to",
        {},
        {{"de",
          {"Keine vorige Version",
           "Es gibt keine vorige Version, zu der der Mäher zurückkehren kann.",
           "Nichts zu tun."}},
         {"en",
          {"No version before",
           "There is no version before this one the mower can go back to.",
           "Nothing to do."}}}}},
      {"OBSTACLE",
       {"An obstacle is in the way: the mower stands with the blade off until the way is seen free",
        {Text("kind", "What held it: a person or animal before an object", false, ObstacleKinds())},
        {{"de",
          {"Hindernis im Weg", "Die Kamera erkennt ein Hindernis im Weg – solange startet der Mäher nicht.",
           "Räum das Hindernis weg und starte dann erneut."}},
         {"en",
          {"Obstacle in the way", "The camera detects an obstacle in the way – the mower does not start while it does.",
           "Clear the obstacle away, then start again."}}}}},
      {"OBSTACLES_COVER_REST",
       {"The plan cut anew by the obstacles kept in mind leaves nothing of the area to mow: the rest of it is left out",
        {Number("left_out", "m", "The paths of the area left unmowed")},
        {{"de",
          {"Rest der Fläche ausgelassen",
           "Gemerkte Hindernisse decken den Rest dieser Fläche ab. Der Mäher lässt ihn aus und fährt mit dem "
           "Auftrag fort.",
           "Nimm die Hindernisse weg und mähe die Fläche später noch einmal."}},
         {"en",
          {"Rest of the area left out",
           "Obstacles kept in mind cover the rest of this area. The mower leaves it out and goes on with the job.",
           "Take the obstacles away and mow the area again later."}}}}},
      {"OLD_SERIAL",
       {"The update is not newer than what runs",
        {},
        {{"de",
          {"Nicht neuer",
           "Dieses Update ist nicht neuer als die laufende Version und wird nicht installiert.",
           "Nutze zum Zurückgehen „Zurück zur vorigen Version“."}},
         {"en",
          {"Not newer",
           "This update is not newer than the running version and is not installed.",
           "To go back, use Back to the version before."}}}}},
      {"OS_CRASH",
       {"MowBite OS ended without its own stop in this boot; it holds the mower after a state other than IDLE",
        {},
        {{"de",
          {"MowBite OS abgestürzt",
           "MowBite OS wurde ohne eigenen Stopp beendet und neu gestartet (Absturz, beendet, Speicher voll). Lief "
           "gerade eine Arbeit, wartet der Mäher auf die Freigabe; im Leerlauf geht es von selbst weiter.",
           "Sieh dir den Mäher und seine Umgebung an und setze dann den Notaus zurück. Kommt es öfter vor, sichere das "
           "Protokoll für eine Meldung."}},
         {"en",
          {"MowBite OS crashed",
           "MowBite OS ended without its own stop and started again (crash, killed, out of memory). If it was "
           "working, the mower waits for a release; in IDLE it goes on by itself.",
           "Look at the mower and around it, then reset the emergency. If it happens again, keep the log for a "
           "report."}}}}},
      {"NO_CHARGE_CONTACTS",
       {"This mower has no charge contacts to dock onto",
        {},
        {{"de",
          {"Keine Ladekontakte", "Für diesen Mäher sind keine Ladekontakte eingetragen, er kann nicht andocken.",
           "Trage die Lage der Ladekontakte in der Plattform-Datei ein."}},
         {"en",
          {"No charge contacts", "No charge contacts are set for this mower, it cannot dock.",
           "Set the position of the charge contacts in the platform file."}}}}},
      {"NO_CHARGE_CURRENT",
       {"Contact with the docking station, but no charge current",
        {Number("current", "A", "The charge current seen; while docking the largest one of the check"), Limit("A")}}},
      {"NO_DOCK", {"The map has no docking station", {}}},
      {"NO_FILE",
       {"The situation has no sound",
        {},
        {{"de", {"Kein Ton", "Für diese Situation hat der Mäher keinen Ton.", "Wähle eine Situation mit Ton."}},
         {"en", {"No sound", "The mower has no sound for this situation.", "Choose a situation that has a sound."}}}}},
      {"NO_DOCK_CONTACT", {"No contact with the docking station", {}}},
      {"NO_HEADING",
       {"The heading is not known yet",
        {Text("align",
              "Set when a command that would align the mower first cannot: ACCURACY no RTK fixed position, BODY the "
              "size of the body not loaded, ROOM too little room around it, FAILED it drove straight ahead and no "
              "heading came; the user drives it 1 to 2 m straight ahead by hand",
              false, {"ACCURACY", "BODY", "ROOM", "FAILED"}),
         Number("needed", "m", "ROOM: the room needed all around the mower"),
         Number("room", "m", "ROOM: the room there is, 0 when an obstacle is nearer"),
         Number("driven", "m", "FAILED: how far it drove"), Number("accuracy", "m", "ACCURACY: the position now"),
         Limit("m")}}},
      {"NO_JOB", {"There is no unfinished job", {}}},
      {"NO_MOWING_AREA", {"The map has no active mowing area", {}}},
      {"NO_OUTLINE", {"There is no outline yet", {}}},
      {"NO_PASSWORD",
       {"SSH needs a password of root first",
        {},
        {{"de",
          {"Kein Passwort", "Für SSH ist noch kein Passwort vergeben.", "Vergib ein Passwort und aktiviere SSH."}},
         {"en", {"No password", "No password is set for SSH yet.", "Set a password and turn SSH on."}}}}},
      {"NO_PLAN",
       {"The planner cannot plan this area as asked",
        {},
        {{"de",
          {"Kein Plan",
           "Der Planer kann für diese Fläche keinen Plan erstellen. Die Fläche wurde übersprungen.",
           "Prüfe die Form der Fläche und die Einstellungen des Planers."}},
         {"en",
          {"No plan",
           "The planner cannot make a plan for this area. The area was skipped.",
           "Check the shape of the area and the settings of the planner."}}}}},
      {"NO_POSITION", {"No position from the localization", {}}},
      {"NO_ROOM",
       {"No room for a calibration drive here",
        {Number("free_length", "m", "The free length in front of the mower"),
         Number("length", "m", "The length the drive needs"), Number("strip_length", "m", "Length of the strip"),
         Number("strip_width", "m", "Width of the strip"),
         Number("station_clearance", "m", "Distance the strip keeps from the docking station"),
         Text("blocked_by", "What ends the longest strip short; the remedy is to drive the mower away from it",
              false, {"station", "obstacle", "edge"})}}},
      {"NO_POSE",
       {"The obstacle sensors give pictures, but the mower does not know where it is or which way it faces, so "
        "nothing they see can be put into the map; the heading comes once the mower drives off",
        {},
        {{"de", {"Richtung noch unbekannt",
                 "Der Mäher kennt seine Position oder Richtung gerade nicht. Die Hinderniserkennung läuft, sobald "
                 "beides da ist; die Richtung kommt mit dem Losfahren.",
                 "Nichts zu tun."}},
         {"en", {"Heading not known yet",
                 "The mower doesn't know its position or heading right now. Obstacle detection runs once it has "
                 "both; the heading comes as it sets off.",
                 "Nothing to do."}}}}},
      {"NO_RTK", {"No RTK fix", {Limit("m")}}},
      {"NO_SPEAKER",
       {"No speaker is confirmed for the mower",
        {},
        {{"de",
          {"Kein Lautsprecher", "Für diesen Mäher ist kein Lautsprecher bestätigt, deshalb spielt er keine Töne.",
           "Bestätige den Lautsprecher in den Ton-Einstellungen."}},
         {"en",
          {"No speaker", "No speaker is confirmed for this mower, so it plays no sounds.",
           "Confirm the speaker in the sound settings."}}}}},
      {"NO_SPACE",
       {"No room for the file: all sounds together have a limit, and the journal keeps its reserve free",
        {},
        {{"de",
          {"Kein Platz", "Auf dem Mäher ist kein Platz mehr für diesen Ton.",
           "Lösche einen anderen eigenen Ton oder wähle eine kleinere Datei."}},
         {"en",
          {"No space", "The mower has no space left for this sound.",
           "Delete another sound of your own or choose a smaller file."}}}}},
      {"NO_SAFETY_MEASUREMENT", {"This platform has no safety measurement yet, so it does not drive by itself", {}}},
      {"NO_SIGNAL",
       {"The camera gives no picture, or its process ended",
        {},
        {{"de", {"Kein Bild", "Die Kamera liefert gerade kein Bild.",
                 "Warte kurz. Bleibt es dabei, starte MowBite OS neu."}},
         {"en", {"No picture", "The camera gives no picture right now.",
                 "Wait a moment. If it stays so, restart MowBite OS."}}}}},
      {"NO_WAY_AROUND",
       {"No way around what the bumper hit; the mower has forgotten the place and mows on as planned after continue",
        {},
        {{"de",
          {"Kein Weg um das Hindernis",
           "Der Mäher ist gegen etwas gestoßen und findet keinen Weg daran vorbei. Er hat sich die Stelle nicht "
           "gemerkt und fährt nach „Weiter“ seinen Plan wie vorher.",
           "Räume das Hindernis weg und wähle dann „Weiter“."}},
         {"en",
          {"No way around the obstacle",
           "The mower bumped into something and finds no way past it. It has not kept the place in mind and "
           "goes on with its plan as before after “Continue”.",
           "Take the obstacle away, then choose “Continue”."}}}}},
      {"ON_DOCK", {"The mower is on the docking station", {Distance(), Limit("m")}}},
      {"OS_TOO_OLD",
       {"The app of the bundle needs a newer OS than the one installed",
        {},
        {{"de",
          {"MowBite OS zu alt",
           "Diese Version der App braucht ein neueres MowBite OS und wird erst danach verwendet.",
           "Aktualisiere zuerst MowBite OS."}},
         {"en",
          {"MowBite OS too old",
           "This version of the app needs a newer MowBite OS and is only used after that.",
           "Update MowBite OS first."}}}}},
      {"OUTLIERS", {"Back on GPS after outliers", {Distance()}}},
      {"OUTSIDE",
       {"The mower left the allowed area, or stood too close to an obstacle or an edge to start a way: no room to turn "
        "there, or the body too far in for the planner",
        {Escape(), EscapeWay(), EscapeTry(), EscapeResult()}}},
      {"OVERSPEED", {"The mower drove faster than it should", {}}},
      {"PART_ORDER",
       {"A part of the upload came out of order",
        {Integer("expected", "", "The part that comes next")},
        {{"de",
          {"Teile durcheinander", "Ein Teil der Datei kam nicht in der richtigen Reihenfolge an.",
           "Lade die Datei noch einmal hoch."}},
         {"en",
          {"Parts out of order", "A part of the file did not arrive in the right order.",
           "Upload the file again."}}}}},
      {"PHOTO_GONE",
       {"The mower does not keep this photo (any more)",
        {},
        {{"de",
          {"Foto nicht mehr da",
           "Der Mäher hat dieses Foto nicht mehr. Er behält nur die neuesten Notaus-Fotos für eine begrenzte Zeit, "
           "und mit dem Ausschalten der Notaus-Fotos löscht er alle.",
           "Nichts zu tun."}},
         {"en",
          {"Photo gone",
           "The mower no longer has this photo. It keeps only the latest emergency photos for a limited time, and "
           "switching emergency photos off deletes them all.",
           "Nothing to do."}}}}},
      {"PLANNER_DATA",
       {"The planner of the bundle keeps its files in another version than the OS installed reads",
        {},
        {{"de",
          {"Planer-Daten passen nicht",
           "Diese Version des Planers speichert ihre Daten anders, als das installierte MowBite OS sie liest, und "
           "wird nicht verwendet.",
           "Installiere eine passende Version des Planers oder von MowBite OS."}},
         {"en",
          {"Planner data doesn't match",
           "This version of the planner stores its data differently than the MowBite OS that is installed reads "
           "it and is not used.",
           "Install a matching version of the planner or of MowBite OS."}}}}},
      {"PLANNER_INTERFACE",
       {"The planner of the bundle speaks another interface than the OS installed",
        {},
        {{"de",
          {"Planer passt nicht",
           "Diese Version des Planers spricht eine andere Schnittstelle als das installierte MowBite OS und wird "
           "nicht verwendet.",
           "Installiere eine passende Version des Planers oder von MowBite OS."}},
         {"en",
          {"Planner doesn't match",
           "This version of the planner speaks another interface than the MowBite OS that is installed and is not "
           "used.",
           "Install a matching version of the planner or of MowBite OS."}}}}},
      {"PLANNER_MISSING", {"The planner is not running", {}}},
      {"PLANNER_TIMEOUT", {"The planner took too long", {}}},
      {"PLANNING_FAILED", {"No plan for the area", {}}},
      {"PLATFORM_CONFIG",
       {"The platform leaves a value of the parameter files unset, it does not start",
        {},
        {{"de",
          {"Plattformwerte fehlen",
           "In den Werten dieses Mähermodells fehlen Pflichtangaben, MowBite OS startet nicht.",
           "Geh zur vorigen Version zurück und sichere das Protokoll für eine Meldung."}},
         {"en",
          {"Platform values missing",
           "Required values of this mower model are missing, MowBite OS does not start.",
           "Go back to the version before and keep the log for a report."}}}}},
      {"PLATFORM_MISMATCH",
       {"The update is built for other platforms than the one of this mower",
        {},
        {{"de",
          {"Update passt nicht zu diesem Mäher",
           "Dieses Update ist für ein anderes Mähermodell gebaut und wird nicht installiert.",
           "Verwende ein Update für dieses Mähermodell."}},
         {"en",
          {"Update is for another mower",
           "This update is built for another mower model and is not installed.",
           "Use an update for this mower model."}}}}},
      {"POINT_TOO_CLOSE", {"The point is too close to the last one", {Distance(), Limit("m")}}},
      {"POSE_LOST", {"The position stopped coming", {}}},
      {"POSITION_JUMP", {"The position jumped back onto GPS", {Distance()}}},
      {"POSITION_ACCURACY",
       {"The position is not accurate enough",
        {Number("accuracy", "m", "Expected error of the position"), Limit("m")}}},
      {"POSITION_UNSTABLE",
       {"The position was lost again and again without the job getting on",
        {Integer("times", "", "Waits for a good position in a row that ended without getting on")}}},
      {"POWER_LOSS",
       {"The mower started again while MowBite OS ran (power, reset, power key, hang); it holds the mower after a "
        "state other than IDLE",
        {},
        {{"de",
          {"Unterbrechung während der Arbeit",
           "Der Mäher ist neu gestartet, während MowBite OS lief: Strom weg, Akku raus, harter Reset, Ein-Taste "
           "gehalten oder ein Hänger. Jede solche Unterbrechung während der Arbeit sperrt den Mäher bis zur "
           "Freigabe. Das ist Absicht, kein Fehler.",
           "Sieh dir den Mäher und seine Umgebung an und setze dann den Notaus zurück. Im Leerlauf sperrt eine "
           "Unterbrechung nicht."}},
         {"en",
          {"Interrupted while working",
           "The mower started again while MowBite OS ran: power cut, battery out, hard reset, power key held or a "
           "hang. Any such interruption during work holds the mower until it is released. This is on purpose, not a "
           "fault.",
           "Look at the mower and around it, then reset the emergency. In IDLE an interruption holds nothing."}}}}},
      {"RAIN", {"It rains", {}}},
      {"REFERENCE_MISMATCH", {"The docking station is not where the map has it", {Distance(), Limit("m")}}},
      {"RESTART_HOLD_STAYS", {"The hold after an unexpected restart could not be removed from data_dir", {}}},
      {"DISARMING_FAILED",
       {"The broker or the OS did not come back open after the login was turned off: the login stays as it was",
        {}}},
      {"LOGIN_NEEDS_NEWER",
       {"The installed MowBite OS or mowbite-host cannot run behind the login, or a switch would go to one that "
        "cannot: update first",
        {}}},
      {"RESPONSE_TOPIC",
       {"The response topic of the request is not rpc/response/<token> with a token of 1 to 64 of A-Z, a-z, 0-9, "
        "dot, underscore and hyphen: nothing was done",
        {}}},
      {"REVERSING",
       {"Reversing takes the points ahead of base_link back and records none",
        {},
        {{"de",
          {"Rückwärts nimmt Punkte zurück",
           "Beim Rückwärtsfahren nimmt die Aufnahme die Punkte vor dem Mäher zurück und setzt keine neuen. Die "
           "Fläche gilt dann nicht mehr als in einem Zug gefahren und wird ohne den genauen Rand gemäht.",
           "Fahre zum Aufnehmen vorwärts."}},
         {"en",
          {"Reversing takes points back",
           "While the mower reverses, the recording takes back the points ahead of it and adds none. The area then "
           "no longer counts as driven in one go and is mowed without the exact edge.",
           "Drive forward to record."}}}}},
      {"RING_CROSSES_ITSELF", {"The ring crosses itself", {}}},
      {"RING_FEW_POINTS", {"The ring has too few points", {Integer("points", "", "Points of the ring"), Limit("")}}},
      {"RING_TOO_SMALL",
       {"The ring encloses too small an area", {Number("area", "m2", "Area of the ring"), Limit("m2")}}},
      {"ROLLED_BACK_BY_HAND",
       {"This revision was taken back by hand and does not come back by itself",
        {},
        {{"de",
          {"Von Hand rückgängig gemacht",
           "Diese Version wurde von Hand rückgängig gemacht und wird nicht von selbst wieder installiert.",
           "Installiere sie bei Bedarf von Hand."}},
         {"en",
          {"Rolled back by hand",
           "This version was rolled back by hand and is not installed again automatically.",
           "Install it by hand if you want it."}}}}},
      {"SAFETY_MISSING", {"The safety node does not answer", {}}},
      {"SAVE_FAILED",
       {"The map could not be saved",
        {Text("code", "What went wrong", false, {"INVALID", "DATUM", "TOO_LARGE", "STORAGE", "NO_ANSWER"})}}},
      {"SCHEDULE",
       {"The schedule: the time of the plan is over, or its areas are paused",
        {Text("detail", "end: the time of the plan is over; pause: the areas are paused in the schedule", false,
              {"end", "pause"})},
        {{"de",
          {"Zeitplan",
           "Der Zeitplan beendet das Mähen: Die Zeit des Plans ist um, oder seine Flächen sind pausiert.",
           "Nichts zu tun. Der nächste Plan setzt den Auftrag fort."}},
         {"en",
          {"Schedule",
           "The schedule ends mowing: the time of the plan is over, or its areas are paused.",
           "Nothing to do. The next plan goes on with the job."}}}}},
      {"SCHEDULED_START",
       {"A plan of the schedule starts within 1800 s; MowBite OS grants no hold for an update until then",
        {Integer("at", "unix s", "When the plan starts")},
        {{"de",
          {"Geplanter Start",
           "Ein Plan des Zeitplans startet in weniger als 30 Minuten. Das Update wartet höchstens 30 Minuten und "
           "endet dann.",
           "Starte ein Update später erneut von Hand. Ein automatisches Update versucht es in der nächsten Nacht "
           "wieder."}},
         {"en",
          {"Scheduled start",
           "A plan of the schedule starts in less than 30 minutes. The update waits at most 30 minutes, then it "
           "ends.",
           "Start an update by hand again later. An automatic update tries again the next night."}}}}},
      {"SCHEMA_NEWER",
       {"The data is newer than this MowBite OS, it does not start",
        {},
        {{"de",
          {"Daten neuer als das System",
           "Die Daten auf dem Mäher stammen von einer neueren Version von MowBite OS, deshalb startet diese nicht.",
           "Installiere die neuere Version wieder."}},
         {"en",
          {"Data newer than the system",
           "The data on the mower comes from a newer version of MowBite OS, this one does not start.",
           "Install the newer version again."}}}}},
      {"SELF_TEST",
       {"The test of the camera after the start is pending or running; it passes on its own",
        {},
        {{"de",
          {"Selbsttest",
           "Die Kamera prüft sich nach dem Start einmal selbst. Das geht nur, wenn der Mäher steht und das Messer aus "
           "ist.",
           "Warte, bis der Test durch ist."}},
         {"en",
          {"Self-test",
           "The camera tests itself once after the start. That only works while the mower stands with the blade off.",
           "Wait until the test is done."}}}}},
      {"SENSOR_MISSING",
       {"A sensor the calibration needs does not report",
        {Number("rate", "1/s", "How often it reports"), Limit("1/s")}}},
      {"SLOPE", {"The ground is too steep", {Number("slope", "deg", "Slope of the ground"), Limit("deg")}}},
      {"START_NOT_OK",
       {"The first start of a newly written system is not good yet; the message lists what fails",
        {},
        {{"de",
          {"Start noch nicht in Ordnung",
           "Der neu installierte Mäher läuft noch nicht ganz: ein Dienst ist ausgefallen, das WLAN fehlt oder "
           "MowBite OS läuft noch nicht.",
           "Warte kurz und bestätige erneut. Bleibt es dabei, sichere die Meldung für eine Nachfrage."}},
         {"en",
          {"Start not OK yet",
           "The newly installed mower isn't fully up: a service failed, the WLAN is missing or MowBite OS isn't "
           "running yet.",
           "Wait a moment and confirm again. If it stays like this, keep the message for a report."}}}}},
      {"START_UNREACHABLE",
       {"No part of the plan can be reached from where the mower stands",
        {},
        {{"de",
          {"Fläche nicht erreichbar",
           "Kein Teil des Plans dieser Fläche ist vom Mäher aus erreichbar. Die Fläche wurde übersprungen.",
           "Prüfe, ob eine befahrbare Fläche den Mäher mit dieser Fläche verbindet."}},
         {"en",
          {"Area out of reach",
           "No part of the plan of this area can be reached from the mower. The area was skipped.",
           "Check that a drivable area connects the mower with this area."}}}}},
      {"CELLULAR",
       {"The data go over the modem and live_cellular of host.cellular_set is off",
        {},
        {{"de",
          {"Livebild nur über WLAN",
           "Der Mäher ist über Mobilfunk verbunden. Um Datenvolumen zu sparen, ist das Livebild deaktiviert.",
           "Warte, bis der Mäher wieder im WLAN ist, oder aktiviere das Livebild unter Einstellungen › Mäher › "
           "Mobilfunk."}},
         {"en",
          {"Live picture over Wi-Fi only",
           "The mower is connected over mobile data. The live picture is off to save data.",
           "Wait until the mower is back on Wi-Fi, or turn on the live picture in Settings › Mower › Mobile data."}}}}},
      {"CONTACT_LOST",
       {"The contact went while the mower stood in the dock: it drives onto the contacts once more",
        {},
        {{"de",
          {"Kontakt verloren",
           "Der Mäher hat im Dock den Kontakt verloren. Nach einem Ton fährt er noch einmal langsam auf die Kontakte.",
           ""}},
         {"en",
          {"Contact lost",
           "The mower lost the contact in the dock. After a tone it drives onto the contacts once more, slowly.",
           ""}}}}},
      {"CONTACTS_CHECK",
       {"Charging on the docking station begins late, its contact goes or the mower has to back off and try again",
        {},
        {{"de",
          {"Ladekontakte prüfen",
           "Beim Andocken beginnt das Laden oft spät, der Kontakt geht verloren, oder der Mäher muss kurz zurücksetzen "
           "und noch einmal auf die Kontakte fahren.",
           "Wische Schmutz von den Kontaktflächen an Mäher und Dock. Wackelt das Dock, verankere es fester."}},
         {"en",
          {"Check the charging contacts",
           "When docking, charging often starts late, the contact drops, or the mower has to back off and drive onto "
           "the contacts again.",
           "Wipe dirt off the contact plates on the mower and the dock. If the dock wobbles, anchor it more firmly."}}}}},
      {"STATION_MOVED",
       {"The mower docked beside the recorded docking station several times in a row",
        {},
        {{"de",
          {"Dock verschoben?",
           "Der Mäher hat mehrmals hintereinander deutlich neben dem aufgenommenen Dock angedockt. Er verschiebt seine "
           "Linie nicht mehr nach dem Gelernten.",
           "Prüfe, ob das Dock verschoben wurde. Wenn ja, nimm es neu auf. Dabei wird auch das beim Andocken Gelernte "
           "vergessen."}},
         {"en",
          {"Dock moved?",
           "The mower docked clearly off the recorded dock several times in a row. It no longer shifts its line by "
           "what it learned.",
           "Check whether the dock was moved. If so, record the dock again, that also forgets what docking "
           "learned."}}}}},
      {"STATION_OUTSIDE",
       {"The docking station lies outside of the areas the mower may drive in",
        {},
        {{"de",
          {"Dock außerhalb der Flächen",
           "Das Dock liegt außerhalb der befahrbaren Flächen. So findet der Mäher keinen Weg ins Dock.",
           "Nimm eine Navigationsfläche um das Dock auf, die an die Mähfläche grenzt."}},
         {"en",
          {"Dock outside the areas",
           "The dock lies outside of the drivable areas. The mower finds no way onto it like that.",
           "Record a navigation area around the dock that touches the mowing area."}}}}},
      {"STILL_ACTIVE",
       {"The release was taken, but the emergency did not end within 2 s",
        {List("bits", "Names of the emergency bits that stay (x-emergency-bits), UNKNOWN for one without a name",
              false)},
        {{"de",
          {"Notaus besteht weiter",
           "Der Mäher hat das Lösen angenommen, aber der Notaus besteht weiter, etwa weil er angehoben ist oder STOP "
           "noch gedrückt ist.",
           "Stelle den Mäher ab, lass STOP los und löse den Notaus noch einmal."}},
         {"en",
          {"Emergency still active",
           "The mower took the release, but the emergency stays, for example because it is lifted or STOP is still "
           "pressed.",
           "Put the mower down, let go of STOP and release again."}}}}},
      {"SHAPE_OUTSIDE",
       {"The body leaves out a part of the shape of the mower: check the outline",
        {},
        {{"de",
          {"Umriss kleiner als der Mäher",
           "Der eingegebene Umriss lässt Teile des Mähers aus. Der Mäher plant und fährt mit dem Umriss und kann "
           "mit dem überstehenden Teil anstoßen.",
           "Miss den Umriss nach und trage ihn so ein, dass er alle Teile des Mähers umschließt."}},
         {"en",
          {"Outline smaller than the mower",
           "The outline entered leaves out parts of the mower. The mower plans and drives with the outline and may "
           "touch things with the part that sticks out.",
           "Measure the outline again and enter it so that it covers every part of the mower."}}}}},
      {"STILL_SAVING", {"The last change of the map is still being saved", {}}},
      {"STILL_STOPPING", {"The last drive is still stopping", {}}},
      {"SILENT", {"The driver tests its silence: the emergency stays until it is over", {}}},
      {"STILL_TILTED", {"The mower is still tilted", {Number("angle", "deg", "Its tilt"), Limit("deg")}}},
      {"STOPPED", {"Stopped by the app or by the logic", {}}},
      {"STORAGE_NOT_WRITABLE",
       {"A file in data_dir cannot be written: nothing starts until it can",
        {Text("file", "The file in data_dir that cannot be written, as os-session.json")},
        {{"de",
          {"Speicher nicht beschreibbar",
           "Der Speicher des Mähers lässt sich nicht beschreiben. Starten ist gesperrt, bis das Schreiben wieder "
           "gelingt.",
           "Starte den Mäher neu. Bleibt es dabei, ist der Speicher voll oder defekt. Sichere dann das Protokoll für "
           "eine Meldung."}},
         {"en",
          {"Storage not writable",
           "The storage of the mower cannot be written. Starting is blocked until writing works again.",
           "Restart the mower. If it stays, the storage is full or broken: keep the log for a report."}}}}},
      {"TILT_UNKNOWN", {"The tilt of the mower is not known", {Seconds()}}},
      {"TIMEOUT", {"It took too long", {StuckTries(), StuckBack()}}},
      {"TURN_SLIDE",
       {"Turning on the spot, the mower slid too far from its place",
        {},
        {{"de",
          {"Beim Drehen auf der Stelle weggerutscht",
           "Auf nassem Rasen oder am Hang können die Räder beim Drehen auf der Stelle rutschen. Der Mäher kam dabei "
           "zu weit von seinem Platz.",
           "Fahre fort, wenn es trockener ist, oder lass die Stelle aus."}},
         {"en",
          {"Slid away while turning on the spot",
           "On wet grass or a slope the wheels can slip while the mower turns on the spot. It got too far from its "
           "place.",
           "Continue once it's drier, or leave out that spot."}}}}},
      {"TOO_BRIGHT", {"The image of the sensor is too bright: glare, a low sun", {}}},
      {"TOO_DARK", {"The image of the sensor is too dark to see", {}}},
      {"TOO_HOT",
       {"The computer of the mower is too hot, the camera pauses",
        {},
        {{"de", {"Zu warm", "Der Rechner des Mähers ist zu warm, deshalb macht die Kamera eine Pause.",
                 "Warte, bis er abgekühlt ist."}},
         {"en", {"Too hot", "The computer of the mower is too hot, so the camera pauses.",
                 "Wait until it has cooled down."}}}}},
      {"TOO_LARGE",
       {"The file or a part of it is too large",
        {Limit("bytes")},
        {{"de", {"Datei zu groß", "Die Datei ist zu groß, erlaubt sind 2 MB.", "Wähle eine kleinere Datei."}},
         {"en", {"File too large", "The file is too large, 2 MB are allowed.", "Choose a smaller file."}}}}},
      {"TOO_LONG",
       {"The sound is too long",
        {Number("seconds", "s", "How long the sound lasts"), Limit("s")},
        {{"de", {"Ton zu lang", "Der Ton ist länger als 30 Sekunden.", "Wähle einen kürzeren Ton."}},
         {"en", {"Sound too long", "The sound is longer than 30 seconds.", "Choose a shorter sound."}}}}},
      {"TOO_MANY_POINTS", {"The ring has too many points", {Limit("")}}},
      {"TRANSIT_FAILED",
       {"No way to the goal",
        {Text("cause",
              "What the planner found: NO_WAY no way with the body in the areas, START_OUTSIDE the mower stands "
              "outside "
              "of them, GOAL_OUTSIDE the goal lies outside, NOT_READY, BAD_REQUEST, SEARCH_LIMIT, INTERNAL",
              false,
              {"NO_WAY", "START_OUTSIDE", "GOAL_OUTSIDE", "NOT_READY", "BAD_REQUEST", "SEARCH_LIMIT", "INTERNAL"})},
        {{"de",
          {"Kein Weg zum Ziel",
           "Der Planer findet keinen Weg zum Ziel, auf dem der ganze Mäher in den befahrbaren Flächen bleibt.",
           "Nimm die Mähfläche oder eine Navigationsfläche bis an das Ziel auf, beim Andocken bis an das Dock und um "
           "es herum. Lege Hindernisflächen nicht zu nah an den Weg."}},
         {"en",
          {"No way to the goal",
           "The planner finds no way to the goal on which the whole mower stays in the drivable areas.",
           "Record the mowing area or a navigation area up to the goal, for docking up to and around the dock. Keep "
           "obstacle areas off the way."}}}}},
      {"UNFINISHED",
       {"An update did not finish; the mower goes back to the revision before it first",
        {},
        {{"de",
          {"Update nicht beendet",
           "Ein früheres Update wurde nicht beendet.",
           "Warte kurz, der Mäher kehrt von selbst zur vorigen Version zurück."}},
         {"en",
          {"Update not finished",
           "An earlier update did not finish.",
           "Wait a moment, the mower goes back to the version before automatically."}}}}},
      {"UNHEALTHY",
       {"After the update MowBite OS did not come up healthy, the mower went back",
        {},
        {{"de",
          {"Update nicht gesund",
           "Nach dem Update lief MowBite OS nicht richtig, deshalb ist der Mäher zur vorigen Version zurückgekehrt.",
           "Nutze weiter die vorige Version. Dieses Update wird nicht mehr von selbst installiert."}},
         {"en",
          {"Update not healthy",
           "After the update MowBite OS did not run properly, the mower went back to the version before.",
           "Keep using the version before. This update is not installed automatically any more."}}}}},
      {"UNKNOWN_REVISION",
       {"The mower does not know this revision",
        {},
        {{"de",
          {"Version unbekannt",
           "Diese Version kennt der Mäher nicht.",
           "Prüfe erneut und wähle eine angezeigte Version."}},
         {"en",
          {"Unknown version",
           "The mower does not know this version.",
           "Check again and choose a version it shows."}}}}},
      {"UNSUPPORTED",
       {"This mower or its system cannot do this",
        {},
        {{"de", {"Nicht möglich", "Dieser Mäher oder sein System kann das nicht.", "Nichts zu tun."}},
         {"en", {"Not possible", "This mower or its system can't do this.", "Nothing to do."}}}}},
      {"UPDATE_NO_SPACE",
       {"No space on the mower to unpack the update",
        {},
        {{"de",
          {"Kein Platz für das Update",
           "Auf dem Mäher ist nicht genug Platz, um das Update zu entpacken.",
           "Versuche es später noch einmal. Bleibt es dabei, sichere das Protokoll für eine Meldung."}},
         {"en",
          {"No space for the update",
           "The mower doesn't have enough space to unpack the update.",
           "Try again later. If it stays so, keep the log for a report."}}}}},
      {"WHEELS_SLIPPING",
       {"The mower got stuck while its wheels turned: they spin on the spot",
        {StuckTries(), StuckBack()},
        {{"de",
          {"Räder drehen durch",
           "Die Räder drehten sich, aber der Mäher kam nicht vom Fleck: nasser Rasen, eine Mulde oder etwas unter dem "
           "Mäher.",
           "Sieh dir die Stelle an und fahre dann fort oder lass sie aus."}},
         {"en",
          {"Wheels spinning",
           "The wheels turned, but the mower didn't get anywhere: wet grass, a hollow or something under the mower.",
           "Look at the spot, then continue or leave it out."}}}}},
      {"WIFI_FAILED",
       {"The mower could not join the WLAN; the connection before stays",
        {},
        {{"de",
          {"WLAN nicht verbunden",
           "Der Mäher konnte sich nicht mit diesem WLAN verbinden. Die bisherige Verbindung bleibt.",
           "Prüfe Namen und Passwort und versuche es noch einmal."}},
         {"en",
          {"WLAN not connected",
           "The mower couldn't join this WLAN. The previous connection stays.",
           "Check the name and password, then try again."}}}}},
      {"WRONG_STATE",
       {"The command does not fit the state of the mower; its action would not be enabled",
        {Text("state", "current_state of robot_state"), Text("sub_state", "current_sub_state of robot_state")}}},
      {"approach_failed", {"The approach to the docking station failed (value of OpenMower)", {}}},
      {"dock_failed", {"The last part onto the contacts failed (value of OpenMower)", {}}},
      {"no_gps", {"No GPS for the way off the docking station (value of OpenMower)", {}}},
      {"path_failed", {"The way off the docking station failed (value of OpenMower)", {}}},
      {"LOST", {"No corrections from the NTRIP caster", {Limit("s")}}},
      {"RESTORED", {"Corrections from the NTRIP caster again", {}}},
      {"REJECTED", {"The NTRIP caster refused the login", {Integer("code", "", "The HTTP status of the caster")}}},
      {"SOURCE_CHANGED",
       {"Corrections from another caster or mountpoint than before",
        {Text("host", "The caster now in use"), Integer("port", "", "Its port"),
         Text("mountpoint", "Its mountpoint"), Text("previous_host", "The caster used before"),
         Integer("previous_port", "", "Its port"), Text("previous_mountpoint", "Its mountpoint")}}},
  };
  return texts;
}

ReasonEntry R(const std::string& code, std::string severity, std::string resume, Json when = Json::object()) {
  const ReasonText& text = ReasonTexts().at(code);
  return {code, std::move(severity), std::move(resume), text.text, text.fields, std::move(when), text.texts};
}

// A reason with texts of its own in one event, where the shared ones would not fit.
ReasonEntry WithTexts(ReasonEntry reason, UserTexts texts) {
  reason.texts = std::move(texts);
  return reason;
}

// STATE: the mower waits for the way to be seen free and then goes on without the user.
ReasonEntry ObstacleWait() {
  return WithTexts(R("OBSTACLE", "warning", "auto"),
                   {{"de",
                     {"Hindernis im Weg",
                      "Die Kamera erkennt ein Hindernis im Weg. Der Mäher wartet mit ausgeschaltetem Messer und fährt "
                      "automatisch weiter, sobald der Weg wieder frei ist.",
                      "Räum das Hindernis aus dem Weg. Achtung: Mäher und Messer laufen von selbst wieder an, sobald "
                      "die Kamera freie Bahn sieht – drück vorher STOP am Mäher, wenn du nah heran musst."}},
                    {"en",
                     {"Obstacle in the way",
                      "The camera detects an obstacle in the way. The mower waits with the blade off and goes on by "
                      "itself once the way is clear again.",
                      "Clear the obstacle out of the way. Caution: the mower and the blade start again by themselves "
                      "once the camera sees a clear path – press STOP at the mower first if you have to get close."}}});
}

// No room to start a way (a turn the follower refused, a start the planner refused): got free, on along the way
// (STUCK).
ReasonEntry EscapeFreed() {
  return WithTexts(R("OUTSIDE", "info", "auto", {{"escape_result", "freed"}}),
                   {{"de",
                     {"Freigefahren",
                      "Der Mäher stand zu dicht an einem Hindernis oder am Rand, um loszufahren. Er ist ein Stück "
                      "freigefahren und macht dort weiter.",
                      "Nichts zu tun."}},
                    {"en",
                     {"Got free",
                      "The mower stood too close to an obstacle or the edge to set off. It drove a little way to get "
                      "free and goes on from there.",
                      "Nothing to do."}}});
}

// The way home found no room to start, and getting free did not help or did not work.
ReasonEntry DockingEscapeFailed(std::string severity, std::string resume) {
  return WithTexts(R("approach_failed", std::move(severity), std::move(resume),
                     {{"cause", "OUTSIDE"}, {"escape_result", "failed"}}),
                   {{"de",
                     {"Befreiung half nicht",
                      "Am Anfang des Wegs zur Ladestation stand der Mäher zu dicht an einem Hindernis oder am Rand. "
                      "Er ist schon ein Stück gefahren, um freizukommen, das hat nicht gereicht.",
                      "Schiebe den Mäher von Hand ein Stück auf freien Rasen."}},
                    {"en",
                     {"Getting free didn't help",
                      "At the start of the way to the docking station the mower stood too close to an obstacle or "
                      "the edge. It already drove a little way to get free, that wasn't enough.",
                      "Push the mower a little way onto open lawn."}}});
}

std::vector<ReasonEntry> Prepend(ReasonEntry first, std::vector<ReasonEntry> rest) {
  rest.insert(rest.begin(), std::move(first));
  return rest;
}

// Getting free did not help or did not work: the pause for OUTSIDE (STATE).
ReasonEntry EscapeFailed() {
  return WithTexts(R("OUTSIDE", "error", "user", {{"escape_result", "failed"}}),
                   {{"de",
                     {"Befreiung half nicht",
                      "Der Mäher steht zu dicht an einem Hindernis oder am Rand, um loszufahren. Er ist schon ein "
                      "Stück gefahren, um freizukommen, das hat nicht gereicht.",
                      "Den Mäher von Hand ein Stück auf freie Fläche schieben und fortsetzen, oder die Stelle "
                      "auslassen."}},
                    {"en",
                     {"Getting free didn't help",
                      "The mower stands too close to an obstacle or the edge to set off. It already drove a little "
                      "way to get free, that wasn't enough.",
                      "Push the mower a little way onto open lawn and continue, or leave the spot out."}}});
}

// A planner that gives no answer as the reason mowing ends and the mower goes home.
ReasonEntry PlannerHome(const std::string& code) {
  return WithTexts(R(code, "warning", "user"),
                   {{"de",
                     {"Planer antwortet nicht",
                      "Der Planer hat beim Mähen nicht geantwortet. Der Mäher fährt zum Dock, der Auftrag "
                      "bleibt erhalten.",
                      "Starte das Mähen später erneut. Bleibt es dabei, starte MowBite OS neu."}},
                    {"en",
                     {"Planner not answering",
                      "The planner didn't answer while mowing. The mower goes to the dock, the job is kept.",
                      "Start mowing again later. If it stays so, restart MowBite OS."}}});
}

// AREA_RECORDED: why the outline does not count as driven forward, with the texts of each value.
Field DrivenReason() {
  // Every help ends in the same sentence.
  const auto texts = [](const char* de_name, const std::string& de_help, const char* de_fix, const char* en_name,
                        const std::string& en_help, const char* en_fix) {
    return UserTexts{
        {"de", {de_name, de_help + "Der Rand wird trotzdem mit den jetzigen Maßen auf der Linie gefahren.", de_fix}},
        {"en", {en_name, en_help + " The edge is driven on the line all the same, with the body of now.", en_fix}}};
  };
  Field field = Text("driven_reason",
                     "Only when driven is false: the first of these that applies; the planner drives the line with the "
                     "body of now. REVERSED is not given since api 74",
                     false,
                     {"MANUAL_POINT", "NO_HEADING", "INTERRUPTED", "REVERSED", "CLOSING", "GAP", "DIRECTION",
                      "SHARP_TURN"});
  field.value_texts = {
      {"MANUAL_POINT",
       texts("Punkte von Hand",
             "Mindestens ein Punkt wurde von Hand gesetzt, deshalb ist nicht belegt, dass der Mäher die Linie vorwärts "
             "gefahren ist.",
             "Damit die jetzigen Maße an der Fläche bleiben, nimm sie vorwärts mit automatischen Punkten neu auf.",
             "Points set by hand",
             "At least one point was set by hand, so nothing shows that the mower drove the line forward.",
             "To keep today's body with the area, record it again driving forward with automatic points.")},
      {"NO_HEADING",
       texts("Richtung unbekannt",
             "Beim Aufnehmen kannte der Mäher seine Fahrtrichtung noch nicht.",
             "Fahre erst einige Meter geradeaus und nimm die Fläche dann neu auf, damit die Maße an ihr bleiben.",
             "Heading unknown",
             "The mower didn't know its heading yet while recording.",
             "Drive straight for a few metres first, then record again to keep the body with the area.")},
      {"INTERRUPTED",
       texts("Aufnahme unterbrochen",
             "Die Position war ungenau, fehlte oder sprang, oder die Räder meldeten keinen Weg.",
             "Nimm die Fläche bei genauer Position neu auf, damit die Maße an ihr bleiben.", "Recording interrupted",
             "The position was inaccurate, missing or jumped, or the wheels reported no travel.",
             "Record again with an accurate position to keep the body with the area.")},
      {"REVERSED",
       texts("Rückwärts gefahren",
             "Beim Aufnehmen ist der Mäher rückwärts gefahren. Die Punkte davor wurden zurückgenommen, die Linie wurde "
             "dort aber nicht in einem Zug vorwärts gefahren.",
             "Nimm die Fläche ohne Rückwärtsfahren neu auf, damit die Maße an ihr bleiben.", "Reversed",
             "The mower reversed while recording. The points ahead of it were taken back, but the line wasn't driven "
             "forward in one go there.",
             "Record the area again without reversing to keep the body with it.")},
      {"CLOSING",
       texts("Anfang nicht überfahren",
             "Am Ende der Aufnahme kreuzte die Spur den Anfang zu steil, oder sie endete mehr als 30 cm davor.",
             "Nimm die Fläche neu auf und fahre am Ende über den Anfang hinaus weiter, bis die Spur ihn flach kreuzt.",
             "Start not driven over",
             "At the end of the recording the track crossed the start too steeply, or it ended more than 30 cm short.",
             "Record again and at the end drive on past the start until the track crosses it at a flat angle.")},
      {"GAP",
       texts("Lücke in der Linie",
             "Zwischen zwei Punkten oder vom letzten zum ersten Punkt liegen mehr als 30 cm.",
             "Fahre langsamer und nimm die Fläche neu auf, damit die Maße an ihr bleiben.", "Gap in the line",
             "Two points, or the last and the first point, are more than 30 cm apart.",
             "Drive more slowly and record again to keep the body with the area.")},
      {"DIRECTION",
       texts("Nicht in Fahrtrichtung",
             "Ein Stück der Linie liegt nicht in Fahrtrichtung des Mähers, etwa nach Rückwärtsfahren oder einem "
             "seitlichen Versatz.",
             "Nimm die Fläche durchgehend vorwärts neu auf, damit die Maße an ihr bleiben.", "Not along the heading",
             "A piece of the line doesn't follow the heading of the mower, for example after reversing or a step "
             "sideways.",
             "Record the area again driving forward all the way to keep the body with it.")},
      {"SHARP_TURN",
       texts("Zu spitze Kehre",
             "Die Linie knickt an einer Stelle um mehr als 120 Grad. Dort ist nicht sicher, in welche Richtung sich "
             "der Mäher gedreht hat.",
             "Fahre Kehren als Bogen und nimm die Fläche neu auf, damit die Maße an ihr bleiben.", "Turn too sharp",
             "The line turns by more than 120 degrees at one spot, where it isn't certain which way the mower turned.",
             "Drive turns as a curve and record again to keep the body with the area.")}};
  return field;
}

// A list of reasons that all wait for the user: codes with their severity.
std::vector<ReasonEntry> User(const std::vector<std::pair<std::string, std::string>>& codes) {
  std::vector<ReasonEntry> out;
  out.reserve(codes.size());
  for (const auto& [code, severity] : codes) out.push_back(R(code, severity, "user"));
  return out;
}

// CALIBRATION_REFUSED: BATTERY_LOW is held to the charge there, so its limit is in %.
std::vector<ReasonEntry> CalibrationRefusals(const std::vector<std::pair<std::string, std::string>>& codes) {
  std::vector<ReasonEntry> reasons = User(codes);
  for (auto& reason : reasons) {
    if (reason.code != "BATTERY_LOW") continue;
    for (auto& field : reason.fields) {
      if (field.name == "limit") field = Limit("%");
    }
  }
  return reasons;
}

EventEntry Event(std::string type, std::string emitter, std::string text, std::vector<Field> fields = {},
                 std::vector<ReasonEntry> reasons = {}, std::string other_severity = "warning",
                 std::string other_resume = "user") {
  return {std::move(type),   std::move(emitter),        std::move(text),        std::move(fields),
          std::move(reasons), std::move(other_severity), std::move(other_resume)};
}

// Why a camera cannot stream, in the order of Camera.msg. A refusal rates each on its own; CAMERA_CHANGED only tells
// that camera.list is another now, so there every reason is a notice.
std::vector<ReasonEntry> CameraReasons(bool notice) {
  const auto rated = [notice](const char* code, const char* severity, const char* resume) {
    return notice ? R(code, "info", "auto") : R(code, severity, resume);
  };
  return {rated("LOCKED_AFTER_CRASH", "warning", "user"),
          rated("NOT_SET_UP", "warning", "user"),
          rated("BLADE_RUNNING", "info", "auto"),
          rated("TOO_HOT", "warning", "auto"),
          rated("NO_SIGNAL", "warning", "user"),
          WithTexts(rated("DRIVER_MISSING", "warning", "auto"),
                    {{"de",
                      {"Mäher meldet sich nicht",
                       "Die Kamera kennt den Zustand des Mähers nicht und zeigt deshalb kein Bild.",
                       "Warte kurz. Bleibt es dabei, starte MowBite OS neu."}},
                     {"en",
                      {"Mower not reporting",
                       "The camera doesn't know the state of the mower and so shows no picture.",
                       "Wait a moment. If it stays so, restart MowBite OS."}}}),
          rated("SELF_TEST", "info", "auto"),
          rated("CELLULAR", "info", "user")};
}

// Why the obstacle sensors do not see, in the order of Obstacles.msg; a notice, a warning as a job starts without sight.
std::vector<ReasonEntry> SightReasons() {
  std::vector<ReasonEntry> reasons;
  for (const char* code : {"NOT_SET_UP", "TOO_DARK", "TOO_BRIGHT", "COVERED", "NO_SIGNAL", "NO_POSE", "TOO_HOT",
                           "SELF_TEST", "LOCKED_AFTER_CRASH"}) {
    reasons.push_back(R(code, "warning", "auto", {{"at_start", true}}));
    reasons.push_back(R(code, "info", "auto"));
  }
  return reasons;
}

// Why a sensor that watches behind the mower does not see, as SightReasons without NOT_SET_UP: a warning each.
std::vector<ReasonEntry> WatchReasons() {
  std::vector<ReasonEntry> reasons;
  for (const char* code :
       {"TOO_DARK", "TOO_BRIGHT", "COVERED", "NO_SIGNAL", "NO_POSE", "TOO_HOT", "SELF_TEST", "LOCKED_AFTER_CRASH"}) {
    reasons.push_back(R(code, "warning", "auto"));
  }
  return reasons;
}

// The triggers of an incident, the reasons of INCIDENT: each a notice without fields of its own.
std::vector<ReasonEntry> IncidentKinds() {
  const auto kind = [](const char* code, const char* text) {
    return ReasonEntry{code, "info", "auto", text, {}, Json::object(), {}};
  };
  return {kind("EMERGENCY", "An emergency began"),
          kind("UNEXPECTED_RESTART", "The OS started again without its own stop"),
          kind("CRASH", "A process of the OS ended without its own end"),
          kind("CALIBRATION_FAILED", "A calibration drive failed"),
          kind("DOCKING_FAILED", "Docking failed"),
          kind("MOW_MOTOR_SPINUP_FAILED", "The blade did not come up to speed"),
          kind("UNDOCKING_FAILED", "Undocking failed"),
          kind("POSITION_JUMP", "The position jumped back onto GPS"),
          kind("FOLLOWER_MISSING", "The path follower did not answer"),
          kind("BLADE_REFUSED", "The driver refused to start the blade"),
          kind("MARK", "The user marked the last minutes (incidents.mark)"),
          kind("STOP", "The mower stopped without a command and no event told a cause (stats.stops)")};
}

// severity and resume of an event that is always a notice.
std::vector<Field> Notice(std::vector<Field> fields) {
  fields.push_back(Text("severity", "Always info", true, {"info"}));
  fields.push_back(Text("resume", "Always auto", true, {"auto"}));
  return fields;
}

const std::vector<std::string> kRecordingActions = {"start_area_recording",
                                                    "start_recording",
                                                    "stop_recording",
                                                    "finish_navigation_area",
                                                    "finish_mowing_area",
                                                    "finish_discard",
                                                    "record_dock",
                                                    "auto_point_collecting_enable",
                                                    "auto_point_collecting_disable",
                                                    "collect_point",
                                                    "start_manual_mowing",
                                                    "stop_manual_mowing",
                                                    "undo_points",
                                                    "point"};

// cause in DOCKING_RETRY and DOCKING_FAILED: the planner (with approach_failed), the dock camera or the start of a
// docking test (with dock_failed).
Field DockingCause() {
  Field field = Text("cause",
                     "Why: the planner gave no way (with approach_failed, a reason in x-reasons), the dock camera did "
                     "not guide the mower, or a docking test started where it cannot measure (with dock_failed, texts "
                     "here); OUTSIDE with approach_failed: no room at the start of the way (for its first turn, or "
                     "the planner refused the start with the body too far in an obstacle or past an edge), escape and "
                     "escape_result tell whether getting free helped",
                     false,
                     {"PLANNER_TIMEOUT", "PLANNER_MISSING", "MARKER_UNAVAILABLE", "MARKER_NOT_SEEN", "MARKER_LOST",
                      "MARKER_MISMATCH", "TEST_START", "OUTSIDE"});
  for (const char* code : {"MARKER_UNAVAILABLE", "MARKER_NOT_SEEN", "MARKER_LOST", "MARKER_MISMATCH"}) {
    field.value_texts[code] = MarkerTexts(code);
  }
  field.value_texts["TEST_START"] = {
      {"de",
       {"Andocktest abgelehnt",
        "Der Mäher steht für den Andocktest nicht passend vor dem Dock; die Meldung nennt den Grund. Das ist kein "
        "Fehler der Hardware.",
        "Stelle den Mäher näher, gerade und mittig vor das Dock und starte den Test neu."}},
      {"en",
       {"Docking test refused",
        "The mower does not stand right in front of the dock for the docking test; the message names the reason. This "
        "is no fault of the hardware.",
        "Place the mower closer, straight and centered in front of the dock and start the test again."}}};
  field.value_texts["OUTSIDE"] = {
      {"de",
       {"Kein Platz zum Losfahren",
        "Am Anfang des Wegs zum Dock stand der Mäher zu dicht an einem Hindernis oder am Rand.",
        "Schiebe den Mäher von Hand ein Stück auf freien Rasen."}},
      {"en",
       {"No room to set off",
        "At the start of the way to the dock the mower stood too close to an obstacle or the edge.",
        "Push the mower a little way onto open lawn."}}};
  return field;
}

// detail with a cause of the dock camera: why its source gave no measurement, a reason of the image (DockMarker.msg)
// or of the camera (Camera.msg, texts as in CAMERA_REFUSED).
Field MarkerDetail() {
  const auto texts = [](const char* de_name, const char* de_fix, const char* en_name, const char* en_fix) {
    return UserTexts{{"de", {de_name, "", de_fix}}, {"en", {en_name, "", en_fix}}};
  };
  Field field = Text("detail", "With a cause of the dock camera: why it gave no measurement", false,
                     {"NO_MARKER", "MARKER_CLIPPED", "MARKER_AMBIGUOUS", "TOO_DARK", "TOO_BRIGHT", "BLURRED",
                      "FIT_REJECTED"});
  field.value_texts = {
      {"NO_MARKER", texts("Kein Marker im Bild", "", "No marker in the image", "")},
      {"MARKER_CLIPPED", texts("Marker am Bildrand abgeschnitten", "", "The marker touches the edge of the image", "")},
      {"MARKER_AMBIGUOUS",
       texts("Mehr als ein Marker im Bild", "Lass nur einen Marker im Blick der Kamera.",
             "More than one marker in the image", "Leave only one marker in view of the camera.")},
      {"TOO_DARK",
       texts("Bild zu dunkel",
             "Prüfe, ob das Dock Strom hat und die Beleuchtung des Markers an ist; sorge sonst für Licht am Dock.",
             "The image is too dark",
             "Check that the dock has power and the marker light is on; otherwise provide light at the dock.")},
      {"TOO_BRIGHT",
       texts("Bild zu hell", "Vermeide Blendung, etwa durch tief stehende Sonne oder eine Lampe hinter dem Dock.",
             "The image is too bright", "Avoid glare, such as a low sun or a lamp behind the dock.")},
      {"BLURRED", texts("Bild unscharf", "Säubere die Linse.", "The image is blurred", "Clean the lens.")},
      {"FIT_REJECTED",
       texts("Marker gefunden, Lage nicht sicher messbar", "",
             "The marker was found, but its position could not be measured reliably", "")}};
  for (const ReasonEntry& camera : CameraReasons(false)) {
    field.values.push_back(camera.code);
    field.value_texts[camera.code] = camera.texts;
  }
  return field;
}

// cause of DOCKING_WITHOUT_MARKER, with the texts of that event: the mower docks, by its position.
Field WithoutMarkerCause() {
  Field field = Text("cause", "Why the dock camera does not guide this try: it cannot measure the marker", true,
                     {"MARKER_UNAVAILABLE"});
  field.value_texts["MARKER_UNAVAILABLE"] = {
      {"de",
       {"Andocken ohne Kamera",
        "Die Kamera zum Dock misst nicht, deshalb dockt der Mäher nach seiner Position an. Das ist ungenauer.",
        "Prüfe die Kamera; die Meldung nennt den Grund."}},
      {"en",
       {"Docking without camera",
        "The dock camera does not measure, the mower docks by its position. That is less exact.",
        "Check the camera; the message names the cause."}}};
  return field;
}

Field Guide() {
  return Text("guide", "What guided the mower onto the station: marker by the dock camera, position by the map", false,
              {"marker", "position"});
}

}  // namespace

const std::map<std::string, std::set<std::string>>& ReasonSymptoms() {
  static const std::map<std::string, std::set<std::string>> symptoms = {
      {"CALIBRATION_FAILED",
       {"CALIBRATION_MISSING", "EMERGENCY", "LEFT_LANE", "NOT_MOVING", "NOT_TURNING", "OVERSPEED", "POSE_LOST",
        "SENSOR_MISSING", "STOPPED", "TIMEOUT"}},
      {"CALIBRATION_REFUSED", {"CALIBRATION_MISSING", "EMERGENCY", "SENSOR_MISSING"}},
      {"CAMERA_CHANGED", {"DRIVER_MISSING", "NO_SIGNAL"}},
      {"CAMERA_REFUSED", {"DRIVER_MISSING", "NO_SIGNAL"}},
      {"CAMERA_UNLOCK_REFUSED", {"FAILED", "TIMEOUT"}},
      {"CORRECTIONS", {"LOST"}},
      {"DOCKING", {"PLANNER_MISSING", "PLANNER_TIMEOUT"}},
      {"DOCKING_FAILED", {"NO_HEADING", "NO_POSITION", "approach_failed", "dock_failed"}},
      {"DOCKING_RETRY", {"approach_failed", "dock_failed"}},
      {"DOCKING_TEST_RUN", {"NO_HEADING", "NO_POSITION", "STOPPED", "approach_failed", "dock_failed"}},
      {"DRIVE",
       {"CANCELED", "CROSS_TRACK", "EMERGENCY", "FOLLOWER_MISSING", "FOLLOWER_REFUSED", "INVALID", "PLANNER_MISSING",
        "PLANNER_TIMEOUT", "POSE_LOST", "STOPPED", "TIMEOUT", "TRANSIT_FAILED"}},
      {"DRIVE_REFUSED", {"EMERGENCY", "FOLLOWER_MISSING", "PLANNER_MISSING"}},
      {"EMERGENCY_RESET_REFUSED", {"DRIVER_MISSING", "NO_ANSWER", "SAFETY_MISSING", "STILL_ACTIVE", "TILT_UNKNOWN"}},
      {"HOST_OS", {"CRASH_LOOP", "DATA_ERROR"}},
      {"INCIDENT", {"*"}},
      {"MANUAL_BLADE_OFF", {"EMERGENCY", "TELEMETRY"}},
      {"MANUAL_MOWING_REFUSED", {"EMERGENCY"}},
      {"MOWING_REFUSED", {"EMERGENCY", "FOLLOWER_MISSING", "PLANNER_MISSING"}},
      {"OBSTACLE_SIGHT", {"NO_POSE", "NO_SIGNAL"}},
      {"RECORDED_BODY_KEPT", {"SAVE_FAILED"}},
      {"RECORDING_REFUSED", {"EMERGENCY", "SAVE_FAILED"}},
      {"REVERSING_WITHOUT_SIGHT", {"NO_POSE", "NO_SIGNAL"}},
      {"SETUP_BLOCKED", {"DRIVER_MISSING", "EMERGENCY", "NO_DATA"}},
      {"SETUP_REFUSED", {"DRIVER_MISSING", "EMERGENCY"}},
      {"SETUP_STEP",
       {"DRIVER_REFUSED", "EMERGENCY", "INTERRUPTED", "LINE_SILENT", "LOGIC_REFUSED", "NOT_APPLIED", "NOT_SEEN",
        "NO_DATA", "NO_LINE", "NO_RESTART", "NO_RETURN", "NO_START", "RESTART_FAILED"}},
      {"SOUND_REFUSED", {"EMERGENCY"}},
      {"STATE",
       {"APPROACH_FAILED", "BLADE_REFUSED", "BLADE_SPINUP_FAILED", "CROSS_TRACK", "EMERGENCY", "FOLLOWER_MISSING",
        "INVALID", "NO_HEADING", "NO_POSITION", "PLANNING_FAILED", "POSE_LOST", "TIMEOUT"}},
      {"UNDOCKING_FAILED", {"no_gps", "path_failed"}},
      {"UNEXPECTED_RESTART", {"*"}},
      {"UPDATE", {"EMERGENCY", "INTERNAL", "INTERRUPTED", "KERNEL_CRASH", "UNFINISHED", "UNHEALTHY"}},
      {"UPDATE_REFUSED",
       {"EMERGENCY", "INTERNAL", "KERNEL_CRASH", "NO_HOLD", "START_NOT_OK", "UNFINISHED", "WIFI_FAILED"}},
  };
  return symptoms;
}

namespace {

// The entries with the class of each reason.
std::vector<EventEntry> Classified(std::vector<EventEntry> entries) {
  for (auto& entry : entries) {
    const auto found = ReasonSymptoms().find(entry.type);
    const std::set<std::string>* symptoms = found == ReasonSymptoms().end() ? nullptr : &found->second;
    for (auto& reason : entry.reasons) {
      const bool symptom = symptoms && (symptoms->count("*") != 0 || symptoms->count(reason.code) != 0);
      reason.cls = symptom ? kSymptom : kCause;
    }
  }
  return entries;
}

}  // namespace

const std::vector<EventEntry>& Events() {
  static const std::vector<EventEntry> events = Classified({
      Event("BOOTED", "bridge", "The OS started; sent again with the same id after the first connect"),
      Event("SHUTDOWN", "bridge", "The OS stops"),
      Event("REMOTE_STOP", "bridge",
            "A stop on mowbite/stop, which needs no login, latched the emergency (bit REMOTE_STOP) while the mower "
            "moved, its blade ran or a job went on: once for each latch, further stops of the same latch give none. "
            "Look at the mower and around it first; only then emergency.reset or STOP held at the mower ends it",
            {Text("client", "Always empty: the client id of a stop is the key to its answers and stays out of events",
                  true),
             Text("severity", "Always warning", true, {"warning"}), Text("resume", "Always user", true, {"user"})}),
      Event("AUTH_WINDOW_REQUESTED", "host",
            "A device asked for the window of the login: the mower beeps until a press of its key, at most 2 min",
            Notice({})),
      Event("AUTH_REQUEST_EXPIRED", "host",
            "A request for the window lapsed: no press in time, the mower left its rest, or a second request let "
            "both lapse",
            Notice({})),
      Event("AUTH_WINDOW_OPENED", "host",
            "A press at the mower (a command as root where it has no key) opened the window of the login: for 10 min "
            "the device that asked for it may arm the login or set the password",
            {Text("severity", "Always warning", true, {"warning"}), Text("resume", "Always auto", true, {"auto"})}),
      Event("AUTH_WINDOW_CLOSED", "host",
            "A press at the mower (a command as root where it has no key) closed the open window of the login before "
            "its time: whoever asked for it can no longer arm the login or set the password",
            Notice({})),
      Event("AUTH_PASSWORD_SET", "host",
            "The password of the login was set at the mower or changed in the app; set at the mower, every device "
            "signs in again, Home Assistant stays",
            {Text("severity", "Always warning", true, {"warning"}), Text("resume", "Always auto", true, {"auto"})}),
      Event("AUTH_DEVICE_ADDED", "host", "An account was added: a device signed in, or Home Assistant got one",
            Notice({Text("device_id", "Id of the account, 10 of a-z and 0-9", true),
                    Text("kind", "device or ha", true, {"device", "ha"}), Text("name", "Its name", true)})),
      Event("AUTH_DEVICE_REVOKED", "host", "An account was taken back, or its device signed out",
            Notice({Text("device_id", "Id of the account, 10 of a-z and 0-9", true),
                    Text("kind", "device or ha", true, {"device", "ha"}), Text("name", "Its name", true)})),
      Event("AUTH_DISARMED", "host",
            "The login was turned off: the broker is open again to anyone on the network, every account is gone",
            {Text("severity", "Always warning", true, {"warning"}), Text("resume", "Always auto", true, {"auto"})}),
      Event("CELLULAR", "host",
            "The mobile connection changed its state, job, way of NTRIP or limit; only on a mower with a modem",
            {Text("severity", "warning in a fault, else info", true, {"info", "warning"}),
             Text("resume", "Always auto", true, {"auto"}),
             Object("cellular", "As host.cellular_get answers", CellularFields())}),
      Event("CELLULAR_LIMIT", "host",
            "The data of the month over the modem reached 80 % of limit_mb, or the limit itself (100 %): then they stop "
            "until the next month, so a push of it may only come over WLAN. Each once a month; pushes and SMS of it "
            "as notify picks data_limit",
            {Integer("percent", "%", "80 or 100", true), Text("month", "YYYY-MM", true),
             Integer("used_mb", "MB", "Data of the month", true), Integer("limit_mb", "MB", "The limit", true),
             Text("severity", "info at 80, warning at 100", true, {"info", "warning"}),
             Text("resume", "Always auto", true, {"auto"})}),
      Event("STATE", "logic", "The state changed; a pause carries its reason",
            Rated(false, {Text("state", "The new state", true,
                               {"IDLE", "AREA_RECORDING", "MOWING", "PAUSED", "UNDOCKING", "DOCKING",
                                "MANUAL_MOWING"}),
                          Text("sub_state", "What IDLE does: a drive, a calibration drive, a step of the setup "
                                            "program that moves the wheels, or the alignment straight ahead for "
                                            "the heading before a command",
                               false, {"DRIVING", "CALIBRATING", "SETUP", "ALIGNING"})}),
            {R("MANUAL", "info", "user"), R("NO_POSITION", "warning", "auto"), R("POSE_LOST", "warning", "auto"),
             R("POSITION_ACCURACY", "warning", "auto"), R("HEADING", "warning", "auto"),
             R("NO_HEADING", "warning", "auto"), R("EMERGENCY", "error", "user"),
             R("NO_SAFETY_MEASUREMENT", "error", "user"), R("MAP_UNKNOWN", "error", "user"),
             R("NO_MOWING_AREA", "error", "user"), R("MAP_MISMATCH", "error", "user"),
             R("MAP_UNREADABLE", "error", "user"), R("BLADE_SPINUP_FAILED", "error", "user"),
             R("BLADE_REFUSED", "error", "user"), R("PLANNING_FAILED", "error", "user"), R("INVALID", "error", "user"),
             R("NOT_ALLOWED", "error", "user"), R("CROSS_TRACK", "error", "user"), EscapeFailed(),
             R("OUTSIDE", "error", "user"),
             R("TIMEOUT", "error", "user"), R("TURN_SLIDE", "error", "user"), R("WHEELS_SLIPPING", "error", "user"),
             R("APPROACH_FAILED", "error", "user"),
             R("FOLLOWER_MISSING", "error", "user"), R("BATTERY_HOT", "warning", "user"),
             R("MOTOR_HOT", "warning", "user"), R("RAIN", "info", "user"), R("DARK", "info", "user"),
             R("SCHEDULE", "info", "user"), ObstacleWait(), R("MAP_CHANGED", "error", "user"),
             R("DOCK_CONTACT", "error", "user"), R("POSITION_UNSTABLE", "error", "user"),
             R("NO_WAY_AROUND", "warning", "user")},
            "error", "user"),
      Event("MOWING_REFUSED", "logic", "A start of mowing was refused", Rated(true),
            User({{"BUSY", "info"},
                  {"HOLD", "info"},
                  {"RAIN", "info"},
                  {"ON_DOCK", "info"},
                  {"STILL_STOPPING", "info"},
                  {"EMERGENCY", "error"},
                  {"NO_SAFETY_MEASUREMENT", "error"},
                  {"STORAGE_NOT_WRITABLE", "error"},
                  {"MAP_UNKNOWN", "error"},
                  {"MAP_MISMATCH", "error"},
                  {"MAP_UNREADABLE", "error"},
                  {"PLANNER_MISSING", "error"},
                  {"FOLLOWER_MISSING", "error"},
                  {"BLADE_NOT_RELEASED", "warning"},
                  {"BATTERY_LOW", "warning"},
                  {"NO_POSITION", "warning"},
                  {"POSITION_ACCURACY", "warning"},
                  {"NO_HEADING", "warning"},
                  {"NO_MOWING_AREA", "warning"},
                  {"NO_DOCK", "warning"},
                  {"DOCK_UNREACHABLE", "warning"},
                  {"NO_DOCK_CONTACT", "warning"},
                  {"REFERENCE_MISMATCH", "warning"},
                  {"BATTERY_HOT", "warning"},
                  {"MOTOR_HOT", "warning"},
                  {"NOT_DOCKED", "info"},
                  {"CLOCK_UNSAFE", "info"},
                  {"DARK", "info"},
                  {"OBSTACLE", "warning"},
                  {"DATA_ROLLBACK", "warning"}})),
      Event("DRIVE_REFUSED", "logic", "A drive (to a point or home) was refused", Rated(true),
            User({{"BUSY", "info"},
                  {"HOLD", "info"},
                  {"ON_DOCK", "info"},
                  {"STILL_STOPPING", "info"},
                  {"ALREADY_THERE", "info"},
                  {"EMERGENCY", "error"},
                  {"NO_SAFETY_MEASUREMENT", "error"},
                  {"STORAGE_NOT_WRITABLE", "error"},
                  {"MAP_UNKNOWN", "error"},
                  {"MAP_MISMATCH", "error"},
                  {"MAP_UNREADABLE", "error"},
                  {"PLANNER_MISSING", "error"},
                  {"FOLLOWER_MISSING", "error"},
                  {"NO_POSITION", "warning"},
                  {"POSITION_ACCURACY", "warning"},
                  {"NO_HEADING", "warning"},
                  {"NO_MOWING_AREA", "warning"},
                  {"NO_DOCK", "warning"},
                  {"NO_CHARGE_CONTACTS", "warning"},
                  {"DOCK_UNREACHABLE", "warning"},
                  {"NO_DOCK_CONTACT", "warning"},
                  {"REFERENCE_MISMATCH", "warning"},
                  {"MARKER_UNAVAILABLE", "warning"},
                  {"OBSTACLE", "warning"}})),
      Event("RECORDING_REFUSED", "logic", "A step of the recording of an area was refused",
            Rated(true, {Text("action", "The step that was refused; point for an automatic point", true,
                              kRecordingActions)}),
            [] {
              // An automatic point is taken again by itself once the position is accurate.
              std::vector<ReasonEntry> reasons = {R("POSITION_ACCURACY", "warning", "auto", {{"action", "point"}}),
                                                  R("REVERSING", "info", "auto")};
              for (auto& reason : User({{"HOLD", "info"},
                                        {"STILL_SAVING", "info"},
                                        {"EMERGENCY", "error"},
                                        {"STORAGE_NOT_WRITABLE", "error"},
                                        {"MAP_UNKNOWN", "error"},
                                        {"MAP_MISMATCH", "error"},
                                        {"SAVE_FAILED", "error"},
                                        {"NO_POSITION", "warning"},
                                        {"POSITION_ACCURACY", "warning"},
                                        {"NO_HEADING", "warning"},
                                        {"NO_DOCK_CONTACT", "warning"},
                                        {"DOCK_TOO_CLOSE", "warning"},
                                        {"NO_OUTLINE", "warning"},
                                        {"RING_FEW_POINTS", "warning"},
                                        {"RING_CROSSES_ITSELF", "warning"},
                                        {"RING_TOO_SMALL", "warning"},
                                        {"TOO_MANY_POINTS", "warning"},
                                        {"POINT_TOO_CLOSE", "warning"}})) {
                reasons.push_back(std::move(reason));
              }
              return reasons;
            }()),
      Event("CALIBRATION_REFUSED", "logic", "A start of the calibration drive was refused", Rated(true),
            CalibrationRefusals({{"BUSY", "info"},
                  {"HOLD", "info"},
                  {"ON_DOCK", "info"},
                  {"STILL_STOPPING", "info"},
                  {"EMERGENCY", "error"},
                  {"NO_SAFETY_MEASUREMENT", "error"},
                  {"STORAGE_NOT_WRITABLE", "error"},
                  {"MAP_UNKNOWN", "error"},
                  {"MAP_MISMATCH", "error"},
                  {"MAP_UNREADABLE", "error"},
                  {"CALIBRATION_MISSING", "error"},
                  {"SENSOR_MISSING", "error"},
                  {"IMU_GRAVITY", "error"},
                  {"NO_POSITION", "warning"},
                  {"POSITION_ACCURACY", "warning"},
                  {"NO_HEADING", "warning"},
                  {"BATTERY_LOW", "warning"},
                  {"NO_MOWING_AREA", "warning"},
                  {"NO_ROOM", "warning"},
                  {"NO_RTK", "warning"},
                  {"GNSS_RATE", "warning"},
                  {"SLOPE", "warning"},
                  {"OBSTACLE", "warning"}})),
      Event("CALIBRATION", "logic", "A phase of the calibration drive began",
            {Text("phase", "The phase", true,
                  {"start", "align", "stand", "line", "spin_left", "spin_right", "evaluate", "end"}),
             Integer("index", "", "Which round of the phase", true),
             Integer("rounds", "", "Only at start: the rounds of the drive, the last index of line"),
             Number("expected_s", "s",
                    "Only at start: about how long the drive takes by its phases, without the evaluation")}),
      Event("CALIBRATED", "logic", "The calibration drive ended with its result",
            {Text("status", "How far the evaluation got", true, {"done", "partial", "not_evaluated", "failed"}),
             Text("summary", "English text of the result", true),
             Text("severity", "info when evaluated, else warning", true, {"info", "warning"})}),
      Event("CALIBRATION_FAILED", "logic", "The calibration drive stopped before its end", Rated(true),
            User({{"STOPPED", "info"},
                  {"POSE_LOST", "warning"},
                  {"POSITION_ACCURACY", "warning"},
                  {"POSITION_JUMP", "warning"},
                  {"BATTERY_LOW", "warning"},
                  {"NO_RTK", "warning"},
                  {"NO_ROOM", "warning"},
                  {"SLOPE", "warning"},
                  {"EMERGENCY", "error"},
                  {"NO_SAFETY_MEASUREMENT", "error"},
                  {"OBSTACLE", "warning"},
                  {"CALIBRATION_MISSING", "error"},
                  {"SENSOR_MISSING", "error"},
                  {"IMU_GRAVITY", "error"},
                  {"TIMEOUT", "error"},
                  {"GYRO_SIGN", "error"},
                  {"GYRO_OFFSET", "error"},
                  {"NOT_STANDING", "error"},
                  {"NOT_TURNING", "error"},
                  {"OVERSPEED", "error"},
                  {"LEFT_LANE", "error"},
                  {"NOT_MOVING", "error"},
                  {"BUSY", "error"}}),
            "error", "user"),
      Event("DRIVE", "logic", "A drive to a point began or ended; the end carries how",
            Rated(false, {Text("phase", "Begin or end of the drive", true, {"start", "end"}),
                          Number("goal_x", "m", "The goal, east of the datum of the map"),
                          Number("goal_y", "m", "The goal, north of the datum of the map"),
                          Bool("arrived", "Whether the mower got there", false)}),
            User({{"DONE", "info"},
                  {"ALREADY_THERE", "info"},
                  {"STOPPED", "info"},
                  {"CANCELED", "info"},
                  {"POSE_LOST", "warning"},
                  {"POSITION_ACCURACY", "warning"},
                  {"HEADING", "warning"},
                  {"TRANSIT_FAILED", "error"},
                  {"FOLLOWER_REFUSED", "error"},
                  {"FOLLOWER_MISSING", "error"},
                  {"PLANNER_TIMEOUT", "error"},
                  {"PLANNER_MISSING", "error"},
                  {"EMERGENCY", "error"},
                  {"NO_SAFETY_MEASUREMENT", "error"},
                  {"STORAGE_NOT_WRITABLE", "error"},
                  {"NOT_ALLOWED", "error"},
                  {"INVALID", "error"},
                  {"CROSS_TRACK", "error"},
                  {"OUTSIDE", "error"},
                  {"TIMEOUT", "error"},
                  {"TURN_SLIDE", "error"},
                  {"WHEELS_SLIPPING", "error"},
                  {"MAP_UNKNOWN", "error"},
                  {"NO_MOWING_AREA", "error"},
                  {"MAP_MISMATCH", "error"},
                  {"MAP_UNREADABLE", "error"}}),
            "error", "user"),
      Event("POSITION_JUMP", "logic", "The position jumped back onto GPS", Rated(true),
            {R("OUTLIERS", "warning", "auto"), R("GAP", "warning", "auto")}, "warning", "auto"),
      Event("OBSTACLE_BUMPED", "logic",
            "The bumper stopped the mower while it drove forwards by itself: from now on it keeps out of the circle "
            "keep_out_r around keep_out_x, keep_out_y ahead of where it stands, until it is back on the docking "
            "station or no way leads past the circle; once per hit",
            Notice({Number("keep_out_x", "m", "Middle of the circle in the map frame"),
                    Number("keep_out_y", "m", "Middle of the circle in the map frame"),
                    Number("keep_out_r", "m", "Radius of the circle: as wide as the mower and the clearance")}),
            {}, "info", "auto"),
      Event("EMERGENCY", "logic", "The emergency began or ended",
            {Bool("emergency", "Whether an emergency stops the mower now"),
             Integer("reason", "", "The bits of the emergency (x-emergency-bits), 0 once it ended", true),
             Text("severity", "error while it lasts, info once it ended", true, {"info", "error"}),
             Text("resume", "user while it lasts, auto once it ended", true, {"auto", "user"}),
             Text("source", "Who released it: rpc for a command over MQTT (action or RPC), button; none when not known",
                  false, {"rpc", "button"})}),
      Event("EMERGENCY_RESET_REFUSED", "logic", "A reset of the emergency was refused",
            Rated(true, {Text("source", "Who asked: rpc for a command over MQTT (action or RPC), button for STOP at "
                                        "the mower; none when not known",
                              false, {"rpc", "button"})}),
            User({{"STILL_ACTIVE", "warning"},
                  {"LATCH_CHANGED", "warning"},
                  {"LEARNING", "warning"},
                  {"SILENT", "warning"},
                  {"STILL_TILTED", "warning"},
                  {"TILT_UNKNOWN", "error"},
                  {"FOREIGN_HOST", "error"},
                  {"DRIVER_MISSING", "error"},
                  {"NO_ANSWER", "error"},
                  {"SAFETY_MISSING", "error"},
                  {"RESTART_HOLD_STAYS", "error"}}),
            "error", "user"),
      Event("UNEXPECTED_RESTART", "logic",
            "MowBite OS started after an end that was not its own stop, or after a kernel crash; hold tells whether "
            "the mower waits for emergency.reset (emergency bit UNEXPECTED_RESTART)",
            Rated(true,
                  {Text("cause", "What ended the OS before; the same as reason, which is NODE_STALLED instead when "
                                 "the watch ended it",
                        true, {"KERNEL_CRASH", "OS_CRASH", "POWER_LOSS"}),
                   Text("detail", "English text of what is known: the line of the kernel or what the OS found", true),
                   Nullable(Integer("crashed_at", "unix s", "When the kernel crashed, null when not known", true)),
                   Text("state_before",
                        "The state before: current_state, DRIVING, CALIBRATING or SETUP for IDLE with a drive; empty "
                        "when not known",
                        true),
                   Nullable(Text("job_id_before", "The job of mowing then, null without one", true)),
                   Bool("hold", "The mower is held until a release, also by a hold from before"),
                   Nullable(Object("stalled", "The node the watch ended the OS for (reason NODE_STALLED), else null",
                                   {Text("node", "Name of the node", true),
                                    Number("seconds", "s",
                                           "How long it gave no sign, or since the start for a node that never came",
                                           true),
                                    Number("limit", "s", "Its limit", true)},
                                   true))}),
            {R("OS_CRASH", "warning", "auto", {{"hold", false}}), R("POWER_LOSS", "warning", "auto", {{"hold", false}}),
             R("NODE_STALLED", "warning", "auto", {{"hold", false}}), R("KERNEL_CRASH", "error", "user"),
             R("OS_CRASH", "error", "user"), R("NODE_STALLED", "error", "user"), R("POWER_LOSS", "error", "user")},
            "error", "user"),
      Event("BLADES", "logic", "The blade started or stopped, as its speed shows",
            {Bool("enabled", "Whether the blade runs")}),
      Event("MANUAL_BLADE_ON", "logic", "manual_mowing.blade_on switched the blade of MANUAL_MOWING on; client names "
                                        "who holds it"),
      Event("MANUAL_BLADE_OFF", "logic",
            "The blade of MANUAL_MOWING went off, and stays off until the next manual_mowing.blade_on",
            Rated(true),
            {R("REQUESTED", "info", "user"), R("STOP", "info", "user"), R("STATE", "info", "user"),
             R("PAUSE", "info", "user"), R("ABORT", "info", "user"), R("IDLE_TIMEOUT", "info", "user"),
             R("ALIVE_TIMEOUT", "warning", "user"), R("EMERGENCY", "warning", "user"),
             R("DOCK_CONTACT", "warning", "user"), R("TELEMETRY", "warning", "user"), R("REFUSED", "warning", "user"),
             R("BLADE_NOT_ALLOWED", "warning", "user")}),
      Event("BATTERY_LOW", "logic", "The battery is low and the mower cannot go home: it stays where it is",
            {Number("battery_voltage", "V", "Voltage of the battery", true),
             Number("limit", "V", "The voltage it fell below", true)}),
      Event("AREA", "logic", "Mowing began in an area",
            {Text("area_id", "Id of the area", true), Text("area_name", "Name of the area", true)}),
      Event("AREA_SKIPPED", "logic", "An area was skipped, or the rest of it (OBSTACLES_COVER_REST)",
            Rated(true, {Text("area_id", "Id of the area", true), Text("area_name", "Name of the area", true)}),
            {R("MANUAL", "info", "auto"), R("SCHEDULE", "info", "auto"), R("BODY_OUT", "warning", "auto"),
             R("NO_PLAN", "warning", "auto"), R("START_UNREACHABLE", "warning", "auto"),
             R("OBSTACLES_COVER_REST", "warning", "auto")},
            "info", "auto"),
      Event("JOB_COMPLETE", "logic", "The job of mowing is done"),
      Event("JOB_RESET", "logic",
            "The job of mowing was dropped, or replaced by a start with another list; job_id names the dropped one"),
      Event("MOW_MOTOR_SPINUP_FAILED", "logic", "The blade did not come up to speed; mowing pauses"),
      Event("UNDOCKED", "logic", "The mower left the docking station"),
      Event("UNDOCKING_FAILED", "logic", "Leaving the docking station failed; the mower stays where it stopped",
            Rated(true), User({{"path_failed", "error"}, {"no_gps", "error"}, {"NO_SAFETY_MEASUREMENT", "error"}}),
            "error", "user"),
      Event("DOCKING", "logic", "The mower goes home to the docking station; the reason tells why", Rated(true),
            {R("MANUAL", "info", "user"), R("BATTERY_CRITICAL", "warning", "user"), R("BATTERY_HOT", "warning", "user"),
             R("BATTERY_LOW", "info", "user"), R("MOTOR_HOT", "warning", "user"), R("RAIN", "info", "user"),
             R("DARK", "info", "user"), PlannerHome("PLANNER_TIMEOUT"), PlannerHome("PLANNER_MISSING"),
             R("SCHEDULE", "info", "auto"), R("TEST", "info", "user"), R("CONTACT_LOST", "info", "auto")},
            "info", "user"),
      Event("DOCKING_DIRECT", "logic",
            "The planner gave no way to the docking station: this try drives straight to the point in front of it, "
            "over ground the logic checked for the body of the mower",
            {PlannerCause(true), Number("distance", "m", "Length of the straight way", true),
             Text("message", "English text for the log", true), Text("severity", "Always warning", true, {"warning"}),
             Text("resume", "Always auto", true, {"auto"})}),
      Event("DOCKING_REALIGN", "logic",
            "Docking by the position missed the gate beside the line or turned off it (gate), or ran up against "
            "something on the line before the contact (runup): the mower drives back to the start of the line and "
            "onto it again instead of a failed try, at most twice in one docking",
            {Text("cause", "Why", true, {"gate", "runup"}),
             Integer("correction", "", "The correction of this docking, from 1", true),
             Integer("of", "", "Corrections in one docking at most", true),
             Text("message", "English text for the log", true), Text("severity", "Always info", true, {"info"}),
             Text("resume", "Always auto", true, {"auto"})}),
      Event("DOCKING_WITHOUT_MARKER", "logic",
            "Where the platform docks by its dock camera and may do without it (dock_guide prefer): this try docks by "
            "the position, as the camera cannot measure the marker",
            {WithoutMarkerCause(), MarkerDetail(), Text("message", "English text for the log", true),
             Text("severity", "Always warning", true, {"warning"}), Text("resume", "Always auto", true, {"auto"})}),
      Event("DOCKED", "logic", "The mower is on the contacts of the docking station; guide only after docking",
            {Guide()}),
      Event("DOCKING_TEST_RUN", "logic",
            "A run of a docking.test series (runs above 1) ended: ok on the contacts without a reason, else the reason "
            "and cause of the DOCKING_FAILED that ends the series, or STOPPED for a run ended on its way",
            Rated(false, {Integer("run", "", "The run, from 1", true), Integer("of", "", "The runs of the series", true),
                          Bool("ok", "Docked"), DockingCause()}),
            User({{"approach_failed", "error"},
                  {"dock_failed", "error"},
                  {"NO_CHARGE_CURRENT", "error"},
                  {"NO_POSITION", "error"},
                  {"NO_HEADING", "error"},
                  {"POSITION_ACCURACY", "error"},
                  {"STOPPED", "info"}}),
            "info", "user"),
      Event("DOCKING_RETRY", "logic", "Docking failed, the next try follows by itself", DockingTries(),
            {DockingEscapeFailed("warning", "auto"), R("approach_failed", "warning", "auto"),
             R("dock_failed", "warning", "auto"),
             R("NO_CHARGE_CURRENT", "warning", "auto")},
            "warning", "auto"),
      Event("DOCKING_FAILED", "logic", "Docking failed for good; the mower waits", DockingTries(),
            Prepend(DockingEscapeFailed("error", "user"),
                    User({{"approach_failed", "error"},
                          {"dock_failed", "error"},
                          {"NO_CHARGE_CURRENT", "error"},
                          {"NO_POSITION", "error"},
                          {"NO_HEADING", "error"},
                          {"POSITION_ACCURACY", "error"}})),
            "error", "user"),
      Event("ALARM", "logic",
            "The alarm of a mower moved or carried off while it stood idle: after a minute on the docking station "
            "moved by the lift sensor or 5 s off the contacts, then taken by a position within 5 m more than 30 m from "
            "the station or more than 2 m outside of the drivable areas. It stays over a restart until alarm.clear "
            "(state none, reason CLEARED)",
            Rated(true, {Text("state", "The alarm now", true, {"none", "moved", "taken"}),
                         Nullable(Integer("since", "unix s",
                                          "When it began, null without a safe clock then and with none", true))}),
            {R("LIFTED", "warning", "user"), R("LEFT_DOCK", "warning", "user"), R("FAR_FROM_DOCK", "error", "user"),
             R("OUTSIDE_AREAS", "error", "user"), R("CLEARED", "info", "auto")},
            "warning", "user"),
      Event("CHARGING_LOST", "logic", "Charging stopped while the mower stood on the docking station; it stays there",
            Rated(true, {Integer("battery_percentage", "%", "Charge of the battery")}),
            User({{"NO_DOCK_CONTACT", "warning"}, {"NO_CHARGE_CURRENT", "warning"}}), "warning", "user"),
      Event("DOCK_RECORDED", "logic", "The docking station was recorded",
            {Text("dock_id", "Id of the docking station", true),
             Number("heading", "rad",
                    "The direction the mower drives onto it, from the point in front of it to the docked place, "
                    "counter-clockwise from east; docked, the mower faces that way with the contacts in front and "
                    "the other way with them behind",
                    true)}),
      Event("DOCK_MOVED", "logic",
            "Docking by the position confirmed the charge 3 times in a row with base_link beyond the limits of what "
            "it learns of the station (docking.learned): it moves the line no further. Once, again after a docking "
            "within the limits",
            Rated(true, {Number("along", "m", "Past the recorded station along its way in, of the last docking", true),
                         Number("across", "m", "Left of its line", true),
                         Number("heading", "deg", "Turned off the heading on it", true)}),
            User({{"STATION_MOVED", "warning"}}), "warning", "user"),
      Event("DOCK_CONTACTS_CHECK", "logic",
            "The contacts of the docking station want a look: over the last 10 tries the median time from the contact "
            "to the confirmed charge above twice the time the check needs, 3 losses of the contact on the station in "
            "IDLE within 7 days, or a nudge in 3 of the last 10 tries. At most once in 7 days, with a safe clock",
            Rated(true, {Nullable(Number("confirm_time", "s", "Median from the contact to the confirmed charge")),
                         Nullable(Number("current", "A", "Median of the charge current then")),
                         Integer("losses", "", "Losses of the contact in IDLE without the mower moved, 7 days", true),
                         Integer("nudges", "", "Tries among the last 10 that backed off once", true)}),
            User({{"CONTACTS_CHECK", "warning"}}), "warning", "user"),
      Event("DOCK_OUTSIDE_AREAS", "logic",
            "The docking station or the point in front of it lies outside of the drivable areas: docking would find no "
            "way. Once when the map or the station change so",
            Rated(true), User({{"STATION_OUTSIDE", "warning"}, {"APPROACH_OUTSIDE", "warning"}}), "warning", "user"),
      Event("AREA_RECORDED", "logic", "An area was recorded and saved",
            {Text("area_id", "Id of the area", true),
             Text("area_type", "mow for a mowing area, nav for a navigation area", true, {"mow", "nav"}),
             Integer("obstacles", "", "Obstacles in it", true), Integer("points", "", "Points of its outline", true),
             Number("area_m2", "m2", "Its area", true),
             Bool("driven",
                  "The outline was driven forward and carries recorded_body, the body the planner drives its line "
                  "with; without it the body of now"),
             DrivenReason(), Integer("obstacles_driven", "", "Obstacles driven like that, with recorded_body", true)}),
      Event("RECORDED_BODY_KEPT", "logic",
            "The areas recorded on this mower could not take the body robot.geometry.set made; they keep the old one",
            Rated(true, {Integer("areas", "", "Areas recorded on this mower, when the map could tell")}),
            {WithTexts(R("SAVE_FAILED", "warning", "user"),
                       {{"de",
                         {"Maße nicht an den Flächen",
                          "Die neuen Maße des Mähers konnten nicht an den mit ihm aufgenommenen Flächen gespeichert "
                          "werden. Diese behalten die alten Maße.",
                          "Ändere die Maße erneut oder nimm die Flächen für den genauen Rand neu auf."}},
                        {"en",
                         {"Dimensions not on the areas",
                          "The new dimensions of the mower couldn't be saved with the areas recorded on it. They keep "
                          "the old ones.",
                          "Change the dimensions again, or record the areas again for the exact edge."}}})},
            "warning", "user"),
      Event("GEOMETRY_CHANGED", "logic", "The dimensions of the mower changed",
            {List("changed", "The keys whose value is another now"),
             List("below_default", "Keys of the body now below the value of the platform"),
             Integer("version", "", "Version of the dimensions after the change", true),
             Text("reason", "BELOW_DEFAULT when below_default is not empty, else SHAPE_OUTSIDE with outside_shape"),
             Text("severity", "warning with a reason, else info", true, {"info", "warning"}),
             Text("message", "English text naming the keys", true),
             {"outside_shape", Type::kArray, "", false,
              "Only when not empty: the parts of robot_shape the body leaves out now, by more than a millimetre",
              {}, false,
              {Text("part", "id of the part", true), Number("by", "m", "How far it reaches out", true)}, ""}},
            {R("BELOW_DEFAULT", "warning", "user"), R("SHAPE_OUTSIDE", "warning", "user")}),
      Event("STORAGE", "logic", "Writing in data_dir failed; the reason tells what, once each time it begins",
            Rated(true), User({{"STORAGE_NOT_WRITABLE", "error"}}), "error", "user"),
      Event("DATA_ROLLBACK", "logic",
            "The data went back to an older backup (restored, at the start while its note is there), or the user "
            "confirmed the map and the note went (confirmed). With confirm nothing mows by itself until then: "
            "MOWING_REFUSED and the actions with DATA_ROLLBACK, schedule.get not available",
            {Text("what", "restored or confirmed", true, {"restored", "confirmed"}),
             Integer("from", "", "With restored: the schema of the data before", false),
             Integer("to", "", "With restored: the schema of the backup that came back", false),
             Text("backup", "With restored: the folder in data_dir that keeps the data before", false),
             Integer("backup_of", "unix s", "With restored: when the backup that came back was made", false),
             Bool("confirm", "With restored: whether the map changed since the update and mowing waits for "
                             "data.rollback.confirm", false),
             Text("severity", "warning with confirm, else info", true, {"info", "warning"}),
             Text("resume", "user with confirm, else auto", true, {"auto", "user"})}),
      Event("SCHEDULE_START", "logic",
            "A plan of the schedule starts: the mower announces it for seconds, then checks again and leaves the "
            "docking station",
            Notice({Integer("seconds", "s", "How long the announcement lasts", true),
                    Integer("until", "unix s", "When it ends", true)})),
      Event("SCHEDULE_START_CANCELED", "logic", "The announced start of a plan was canceled; the plan does not mow",
            Notice({Text("source", "What canceled it", true, {"emergency", "rpc", "undocked", "hold"})})),
      Event("INCIDENT", "stats",
            "An incident is kept: the journal of all processes around a trigger, for incidents.get and "
            "incidents.download",
            Rated(true, {Text("incident", "The id of the incident", true),
                         Text("detail", "The reason of the trigger or the emergency bits, empty for none", true),
                         Bool("safety", "Whether the trigger is about safety: kept longest")}),
            IncidentKinds(), "info", "auto"),
      Event("MAP_DATUM", "map", "The map does not fit the datum of the GNSS: no mowing",
            Rated(true, {Text("state", "How it does not fit", true, {"mismatch", "unbound"})}),
            User({{"MAP_MISMATCH", "error"}}), "error", "user"),
      Event("CORRECTIONS", "ntrip", "The RTK corrections from the NTRIP caster changed",
            {Text("reason", "What changed (x-reasons)", true), Text("message", "English text", true),
             Text("severity", "How bad it is", true, {"info", "warning", "error"}),
             Text("resume", "auto when it goes on by itself, user when it waits for the user", false,
                  {"auto", "user"})},
            {R("LOST", "warning", "auto"), R("RESTORED", "info", "auto"), R("REJECTED", "error", "user"),
             R("SOURCE_CHANGED", "warning", "auto")}),
      Event("OPENMOWER_SWITCH", "net",
            "The MowBite Updater took openmower.back: it switches back to OpenMower, MowBite OS stops on the way; "
            "how it went is in openmower.status",
            {Text("reason", "Always BACK", true), Text("message", "English text", true),
             Text("severity", "How bad it is", true, {"info", "warning", "error"}),
             Text("resume", "auto when it goes on by itself, user when it waits for the user", false,
                  {"auto", "user"})},
            {WithTexts(R("BACK", "info", "auto"),
                       {{"de",
                         {"Zurück zu OpenMower",
                          "Der MowBite Updater hat den Weg zurück zu OpenMower übernommen. MowBite OS stoppt dabei, "
                          "die App verliert für ein paar Minuten die Verbindung.",
                          ""}},
                        {"en",
                         {"Going back to OpenMower",
                          "The MowBite Updater took over the way back to OpenMower. MowBite OS stops on the way, the "
                          "app loses the connection for a few minutes.",
                          ""}}})},
            "info", "auto"),
      Event("CAMERA_CHANGED", "camera",
            "A camera of camera.list can stream again, or no longer and why, or streams with other protocols or at "
            "another size. Viewers of a camera that no longer can stream, and viewers over a protocol it no longer "
            "has, were disconnected; another size alone disconnects nobody",
            Notice({Text("camera_id", "Its id in camera.list", true), Bool("available", "Whether it can stream now"),
                    Text("reason", "Why not, only while it is not available (x-reasons)"),
                    Text("message", "English text for the log, only with a reason"),
                    Names("protocols", "Its protocols now, as camera.list has them"),
                    Integer("width", "", "Width of the picture in pixels now", true),
                    Integer("height", "", "Height of the picture in pixels now", true)}),
            CameraReasons(true), "info", "auto"),
      Event("OBSTACLE_SEEN", "obstacles",
            "A new entry in vision.obstacles.list; once per entry, after its photo or without one when none came. "
            "Shown only while obstacle_mode is show or more",
            Notice({Integer("obstacle_id", "", "Its id in vision.obstacles.list", true),
                    Text("kind", "What it is", true, ObstacleKinds()),
                    Text("class", "As the model names it, empty for UNKNOWN"),
                    Number("confidence", "", "Score of the model, 0 to 1"),
                    Number("x", "m", "Middle in the map frame"), Number("y", "m", "Middle in the map frame"),
                    Number("r", "m", "Radius on the ground"), Text("camera_id", "The sensor that saw it"),
                    Text("action", "What the mower did", true, ObstacleActions()),
                    Bool("image", "It has a photo")})),
      Event("EMERGENCY_PHOTO", "obstacles",
            "The photo of the camera the mower moved towards, from just before an emergency began (EMERGENCY with "
            "emergency true), once it is kept; only with emergency_photos on and where emergency.image is offered. "
            "Never for a photo the setting obstacle_photos_people keeps out",
            Notice({Text("emergency_id", "The id of the EMERGENCY event it belongs to", true),
                    Text("camera_id", "The camera, an id of camera.list", true),
                    Object("image", "The photo, for emergency.image",
                           {Text("name", "For emergency.image; stays while the photo stays", true),
                            Text("sha256", "sha256 of the JPEG", true), Integer("bytes", "B", "Size of the JPEG", true),
                            Text("type", "Always image/jpeg", true, {"image/jpeg"})},
                           true)})),
      Event("OBSTACLE_AVOIDED", "obstacles",
            "The mower drives around an entry of vision.obstacles.list: it keeps out of the circle keep_out_r around "
            "x, y and leaves left_out m of the paths of its job unmowed; once per circle",
            Notice({Integer("obstacle_id", "", "Its id in vision.obstacles.list", true),
                    Text("area_id", "The area of the job"), Text("area_name", "Its name"),
                    Number("x", "m", "Middle of the circle in the map frame"),
                    Number("y", "m", "Middle of the circle in the map frame"),
                    Number("keep_out_r", "m", "Radius of the circle: the thing, its uncertainty and the clearance"),
                    Number("left_out", "m", "The paths of the job left unmowed for it")}),
            {}, "info", "auto"),
      Event("OBSTACLES_CLEARED", "obstacles", "vision.obstacles.clear removed one entry or all",
            Notice({Nullable(Integer("obstacle_id", "", "The entry, null for all", true))})),
      Event("OBSTACLE_SIGHT", "obstacles",
            "The obstacle sensors see again, or no longer and why, after 2 s in the new state; once more with "
            "at_start as a job starts while they do not see. Only while obstacle_mode is show or more",
            {Bool("ok", "All of them see"), Text("reason", "Why not, only without ok (x-reasons)"),
             Text("source", "The sensor without sight, only without ok"),
             Bool("at_start", "Only true: a job starts without sight; reason and source as in vision.obstacles.list",
                  false),
             Text("severity", "warning with at_start, else info", true, {"info", "warning"}),
             Text("resume", "Always auto", true, {"auto"})},
            SightReasons(), "info", "auto"),
      Event("OBSTACLE_STATUS_MISSING", "logic",
            "The logic gets no obstacles/status for 3 s while obstacle_mode is show or more and a job runs (mowing, "
            "undocking, docking, a drive to a point): the obstacle detection does not run, its sensors count as without "
            "sight. Once per loss, ok again once a status comes. A reminder only: nothing holds the mower for it",
            {Bool("ok", "The status comes again"),
             Number("age_s", "s", "Only without ok: since the last status, or since obstacle_mode wanted one"),
             Text("severity", "warning without ok, else info", true, {"info", "warning"}),
             Text("resume", "Always auto", true, {"auto"})},
            {}, "warning", "auto"),
      Event("REVERSING_WITHOUT_SIGHT", "logic",
            "Docking, or mowing that backs out of where a path got stuck (STUCK), drives backwards although a sensor "
            "that watches behind the mower (obstacle_watch_sources) does not see: it waited for it up to "
            "obstacle_watch_wait s. Once per docking or backing out, only while obstacle_mode is stop or more, never "
            "for a sensor that is not set up. A reminder only: the sight of OBSTACLE_SIGHT stays as it was",
            {Text("reason", "Why it does not see (x-reasons)"), Text("source", "The sensor, e.g. rear"),
             Text("severity", "Always warning", true, {"warning"}), Text("resume", "Always auto", true, {"auto"})},
            WatchReasons(), "warning", "auto"),
      Event("STUCK", "logic",
            "A path of mowing got stuck (no progress, or the wheels turned while the mower stood): the mower backs "
            "out stuck_back_distance m straight along its heading, the blade off until the path goes on, the watch "
            "sensors asked like a leg backwards of docking and things behind holding it, then goes on along the path "
            "from there. Without the pose changing backwards, or after stuck_tries tries at one place, mowing pauses "
            "for the reason instead. OUTSIDE: the follower refused the turn at the start of a way, or the planner the "
            "start itself with the body too far in an obstacle of the map or past an edge, and the follower found "
            "room up to 0.5 m straight ahead, on an arc ahead or straight back (escape, escape_way); the mower drove "
            "there at stuck_back_speed, the blade off, objects ahead holding it, backwards only while a watch sensor "
            "sees, and goes on along the way from there (escape_result freed, try and tries 1); the way home the "
            "same, then it asks for the way again. Up to 3 tries at a place (escape_try); refused there again, mowing "
            "pauses with OUTSIDE and escape_result failed, the way home counts a try of docking (approach_failed, "
            "cause OUTSIDE)",
            Rated(true, {Integer("try", "", "This try at the place, from 1", true),
                         Integer("tries", "", "Tries at one place at most", true)}),
            {R("TIMEOUT", "info", "auto"), R("WHEELS_SLIPPING", "info", "auto"), EscapeFreed()}, "info", "auto"),
      Event("METHODS_CHANGED", "bridge",
            "rpc.methods lists other methods than before: the changes of one second together, also those of the start",
            Notice({Names("added", "Methods offered now"), Names("removed", "Methods no longer offered")})),
      SetupStepEvent(),
      SetupProgramEvent(),
      SetupNoteEvent(),
  });
  return events;
}

std::vector<ReasonEntry> CameraRefusals() {
  std::vector<ReasonEntry> reasons = {R("CAMERA_BUSY", "info", "user")};
  for (auto& reason : CameraReasons(false)) reasons.push_back(std::move(reason));
  return reasons;
}

std::vector<ReasonEntry> OpenMowerRefusals() {
  return {WithTexts(R("UPDATER", "info", "user"),
                    {{"de",
                      {"Updater nicht bereit",
                       "Der MowBite Updater antwortet nicht oder hat den Wechsel nicht angenommen.",
                       "Warte kurz und versuche es noch einmal. Hilft das nicht, öffne die Seite des Updaters."}},
                     {"en",
                      {"Updater not ready", "The MowBite Updater doesn't answer or didn't take the switch.",
                       "Wait a moment and try again. If that doesn't help, open the updater's own page."}}}),
          WithTexts(R("SWITCHING", "info", "user"),
                    {{"de", {"Wechsel läuft", "Ein Wechsel läuft schon.", "Warte, bis er fertig ist."}},
                     {"en", {"Switch running", "A switch is running already.", "Wait until it has finished."}}}),
          WithTexts(R("HOLD", "info", "user"),
                    {{"de",
                      {"Update läuft",
                       "Es läuft gerade ein Update. Der Wechsel zurück zu OpenMower ist erst danach wieder möglich.",
                       "Warte, bis das Update fertig ist, und versuche es dann noch einmal."}},
                     {"en",
                      {"Update running",
                       "An update is running. Until it's done, going back to OpenMower isn't possible.",
                       "Wait until the update has finished, then try again."}}}),
          WithTexts(R("ALARM", "warning", "user"),
                    {{"de",
                      {"Alarm aktiv",
                       "Der Mäher wurde bewegt oder weggetragen, und der Alarm ist noch aktiv. Solange ist der Wechsel "
                       "zurück zu OpenMower nicht möglich.",
                       "Sieh nach dem Mäher, hebe den Alarm in der App auf und versuche es noch einmal."}},
                     {"en",
                      {"Alarm on",
                       "The mower was moved or carried off, and the alarm is still on. Until it ends, going back to "
                       "OpenMower isn't possible.",
                       "Check on the mower, end the alarm in the app and try again."}}}),
          WithTexts(R("NOT_AT_REST", "info", "user"),
                    {{"de",
                      {"Mäher nicht in Ruhe",
                       "Der Wechsel zurück zu OpenMower ist nur möglich, wenn der Mäher nichts tut und kein Notaus "
                       "anliegt.",
                       "Warte, bis der Mäher fertig ist und im Dock steht, und versuche es dann noch einmal."}},
                     {"en",
                      {"Mower not at rest",
                       "Going back to OpenMower only works while the mower does nothing and no emergency stop is on.",
                       "Wait until the mower is done and in the dock, then try again."}}}),
          WithTexts(R("BLADE_ON", "info", "user"),
                    {{"de",
                      {"Messer läuft", "Das Messer läuft, oder es ist nicht bekannt, dass es steht.",
                       "Warte, bis das Messer steht, und versuche es dann noch einmal."}},
                     {"en",
                      {"Blade running", "The blade runs, or it isn't known to stand still.",
                       "Wait until the blade has stopped, then try again."}}}),
          WithTexts(R("NOT_DOCKED", "info", "user"),
                    {{"de",
                      {"Nicht im Dock", "Der Wechsel zurück zu OpenMower ist nur möglich, wenn der Mäher im Dock "
                                        "steht.",
                       "Schicke den Mäher ins Dock und versuche es dann noch einmal."}},
                     {"en",
                      {"Not docked", "Going back to OpenMower only works while the mower is in the dock.",
                       "Send the mower to the dock, then try again."}}})};
}

std::vector<ReasonEntry> CameraUnlockRefusals() {
  return {WithTexts(R("NOT_LOCKED", "info", "user"),
                    {{"de", {"Nicht gesperrt", "Diese Kamera ist nicht nach einem Absturz gesperrt.", "Nichts zu tun."}},
                     {"en", {"Not locked", "This camera isn't locked after a crash.", "Nothing to do."}}}),
          WithTexts(R("NOT_AT_REST", "info", "user"),
                    {{"de",
                      {"Mäher nicht in Ruhe",
                       "Eine Kamera wird nur entsperrt, wenn der Mäher steht, nichts tut und das Messer still steht. "
                       "Stürzte das System erneut ab, wäre der Mäher sonst ohne Steuerung.",
                       "Warte, bis der Mäher fertig ist oder im Dock steht, und versuche es dann noch einmal."}},
                     {"en",
                      {"Mower not at rest",
                       "A camera is unlocked only while the mower stands, does nothing and the blade is still. If the "
                       "system crashed again, the mower would otherwise be out of control.",
                       "Wait until the mower is done or in the dock, then try again."}}}),
          WithTexts(R("UNSUPPORTED", "info", "user"),
                    {{"de", {"Nicht möglich", "Diese Kamera lässt sich nicht aus der App entsperren.", "Nichts zu tun."}},
                     {"en", {"Not possible", "This camera can't be unlocked from the app.", "Nothing to do."}}}),
          WithTexts(R("FAILED", "warning", "user"),
                    {{"de",
                      {"Entsperren fehlgeschlagen", "Die Sperre der Kamera ließ sich nicht löschen.",
                       "Versuche es erneut. Bleibt es dabei, sichere das Protokoll für eine Meldung."}},
                     {"en",
                      {"Unlock failed", "The lock of the camera couldn't be deleted.",
                       "Try again. If it stays, keep the log for a report."}}}),
          WithTexts(R("TIMEOUT", "warning", "user"),
                    {{"de",
                      {"Keine Antwort", "Die Kamera hat auf das Entsperren nicht rechtzeitig geantwortet.",
                       "Sieh in der Kameraliste nach, ob sie wieder verfügbar ist, sonst versuche es noch einmal."}},
                     {"en",
                      {"No answer", "The camera didn't answer the unlock in time.",
                       "Check the camera list whether it is available again, else try again."}}})};
}

std::vector<ReasonEntry> SoundRefusals() {
  std::vector<ReasonEntry> reasons =
      User({{"NO_FILE", "info"}, {"EMERGENCY", "info"}, {"NOT_MP3", "info"}, {"TOO_LARGE", "info"},
            {"TOO_LONG", "info"}, {"CHECKSUM", "info"}, {"PART_ORDER", "info"}, {"NO_SPACE", "warning"},
            {"NO_SPEAKER", "info"}});
  reasons.push_back(WithTexts(
      R("NOT_READY", "info", "user"),
      {{"de",
        {"Ton noch nicht bereit",
         "Der Ton wird noch zum Lautsprecher des Mähers übertragen, oder der Lautsprecher antwortet noch nicht.",
         "Warte kurz und versuche es noch einmal."}},
       {"en",
        {"Sound not ready",
         "The sound is still being copied to the speaker of the mower, or the speaker does not answer yet.",
         "Wait a moment and try again."}}}));
  reasons.push_back(WithTexts(
      R("BUSY", "info", "user"),
      {{"de",
        {"Upload läuft", "Gerade wird schon ein anderer Ton hochgeladen oder geprüft.",
         "Warte kurz und versuche es noch einmal."}},
       {"en",
        {"Upload in progress", "Another sound is being uploaded or checked right now.",
         "Wait a moment and try again."}}}));
  return reasons;
}

// A shared reason without its fields, where this event sends none of them.
ReasonEntry NoFields(ReasonEntry reason) {
  reason.fields.clear();
  return reason;
}

// The texts of a reason the updater shares with the logic, in the words of the update.
ReasonEntry ForUpdate(ReasonEntry reason, UserText de, UserText en) {
  return WithTexts(std::move(reason), {{"de", std::move(de)}, {"en", std::move(en)}});
}

std::vector<ReasonEntry> UpdateRefusals() {
  return {ForUpdate(R("NOT_AT_REST", "info", "user"),
                    {"Mäher nicht in Ruhe", "Das geht nur, wenn der Mäher nichts tut.",
                     "Warte, bis der Mäher fertig ist, oder beende den Mähvorgang und versuche es erneut."},
                    {"Mower not at rest", "This only works while the mower does nothing.",
                     "Wait until the mower is done, or stop the mow and try again."}),
          ForUpdate(R("MODEM_FAILED", "warning", "user"),
                    {"Modem antwortet nicht", "Das Mobilfunkmodem hat nicht oder nicht wie erwartet geantwortet.",
                     "Warte kurz und versuche es noch einmal. Klappt es weiterhin nicht, starte das Modem unter "
                     "Einstellungen › Mäher › Mobilfunk neu."},
                    {"Modem not answering", "The mobile modem didn't answer, or not as expected.",
                     "Wait a moment and try again. If it still doesn't work, restart the modem in Settings › Mower › "
                     "Mobile data."}),
          ForUpdate(R("ESIM_FAILED", "warning", "user"),
                    {"eSIM-Schritt gescheitert", "Die eSIM hat den Schritt abgelehnt, oder er ist gescheitert.",
                     "Versuche es erneut und prüfe beim Herunterladen eines Profils den Aktivierungscode. Klappt es "
                     "weiterhin nicht, frage bei deinem Anbieter nach, ob der Code noch gültig ist."},
                    {"eSIM step failed", "The eSIM refused the step, or it failed.",
                     "Try again, and check the activation code when downloading a profile. If it still doesn't work, "
                     "ask your provider whether the code is still valid."}),
          ForUpdate(R("NOT_FOUND", "info", "user"),
                    {"Profil nicht gefunden", "Dieses eSIM-Profil ist nicht auf dem Mäher.",
                     "Lade die Liste der Profile neu."},
                    {"Profile not found", "This eSIM profile isn't on the mower.", "Reload the list of profiles."}),
          ForUpdate(R("PROTECTED", "info", "user"),
                    {"Profil geschützt", "Das Profil des Herstellers bleibt auf der eSIM.",
                     "Dieses Profil kann deaktiviert, aber nicht gelöscht werden."},
                    {"Profile protected", "The maker's profile stays on the eSIM.",
                     "This profile can be turned off, but not deleted."}),
          ForUpdate(R("NO_TRIAL_KERNEL", "info", "user"),
                    {"Kein Kernel zum Testen", "Auf dem Mäher liegt kein Kernel, den der Installer zum Testen "
                     "geschrieben hat.", "Schreibe den Kernel mit dem Installer noch einmal."},
                    {"No kernel to test", "There's no kernel on the mower that the installer wrote for a test.",
                     "Write the kernel again with the installer."}),
          ForUpdate(R("BUSY", "info", "user"),
                    {"Beschäftigt", "Gerade läuft schon ein Update, oder MowBite OS startet oder arbeitet.",
                     "Warte kurz und versuche es noch einmal."},
                    {"Busy", "An update is already running, or MowBite OS is starting or working.",
                     "Wait a moment and try again."}),
          ForUpdate(NoFields(R("HOLD", "info", "user")),
                    {"Update läuft", "Gerade läuft ein Update, deshalb geht das jetzt nicht.",
                     "Warte, bis das Update fertig ist."},
                    {"Update running", "An update is running, so this can't be done now.",
                     "Wait until the update has finished."}),
          ForUpdate(R("EMERGENCY", "warning", "user"),
                    {"Notaus", "Ein Notaus oder die Neustart-Sperre ist aktiv, deshalb geht das jetzt nicht.",
                     "Prüfe den Mäher und seine Umgebung und setze dann den Notaus zurück."},
                    {"Emergency", "An emergency or the restart lock is active, so this can't be done now.",
                     "Check the mower and its surroundings, then reset the emergency."}),
          ForUpdate(R("INVALID", "info", "user"),
                    {"Anfrage ungültig", "Der Mäher hat diese Anfrage nicht angenommen.",
                     "Aktualisiere die App und versuche es noch einmal."},
                    {"Request not valid", "The mower didn't accept this request.", "Update the app, then try again."}),
          R("NO_NEWER", "info", "user"),
          R("UNKNOWN_REVISION", "info", "user"),
          R("NOT_UPDATING", "info", "user"),
          R("NO_PREVIOUS", "info", "user"),
          R("UNFINISHED", "warning", "user"),
          R("KERNEL_CRASH", "warning", "user"),
          R("NO_HOLD", "warning", "user"),
          R("SCHEDULED_START", "info", "user"),
          R("UNSUPPORTED", "info", "user"),
          R("START_NOT_OK", "warning", "user"),
          R("WIFI_FAILED", "warning", "user"),
          R("NO_PASSWORD", "info", "user"),
          ForUpdate(NoFields(R("FAILED", "warning", "user")),
                    {"Fehlgeschlagen", "Der Mäher konnte die Einstellung nicht übernehmen.",
                     "Versuche es erneut. Bleibt es dabei, sichere das Protokoll für eine Meldung."},
                    {"Failed", "The mower couldn't apply the setting.",
                     "Try again. If it stays, keep the log for a report."}),
          R("INTERNAL", "error", "user")};
}

// Why the gate waits, why an update ended, why a revision is not installed by itself.
std::vector<ReasonEntry> UpdateReasons() {
  return {R("UNFINISHED", "warning", "auto"),
          ForUpdate(R("EMERGENCY", "warning", "user"),
                    {"Notaus", "Das Update wartet, bis kein Notaus und keine Neustart-Sperre mehr aktiv ist.",
                     "Prüfe den Mäher und seine Umgebung und setze dann den Notaus zurück."},
                    {"Emergency", "The update waits until no emergency and no restart lock is active.",
                     "Check the mower and its surroundings, then reset the emergency."}),
          ForUpdate(R("KERNEL_CRASH", "warning", "user"),
                    {"Kernel-Absturz",
                     "Das Betriebssystem des Mähers ist abgestürzt und neu gestartet. Das Update wartet, bis der "
                     "Notaus zurückgesetzt ist.",
                     "Prüfe den Mäher und seine Umgebung und setze dann den Notaus zurück."},
                    {"Kernel crash",
                     "The operating system of the mower crashed and restarted. The update waits until the emergency "
                     "is reset.",
                     "Check the mower and its surroundings, then reset the emergency."}),
          ForUpdate(R("BUSY", "info", "auto"),
                    {"Mäher arbeitet", "Das Update wartet, bis der Mäher im Leerlauf ist.",
                     "Nichts zu tun, oder beende die Arbeit."},
                    {"Mower working", "The update waits until the mower is idle.", "Nothing to do, or end the work."}),
          ForUpdate(R("NO_DOCK_CONTACT", "warning", "auto"),
                    {"Nicht im Dock", "Das Update wartet, bis der Mäher auf den Ladekontakten steht.",
                     "Fahre den Mäher ins Dock."},
                    {"Not in the dock", "The update waits until the mower stands on the charging contacts.",
                     "Drive the mower into the dock."}),
          R("NO_HOLD", "warning", "auto"),
          R("SCHEDULED_START", "info", "auto"),
          R("JOB_OPEN", "info", "user"),
          R("BAD_BUNDLE", "error", "user"),
          R("BAD_SIGNATURE", "error", "user"),
          R("BAD_ORIGIN", "error", "user"),
          R("OLD_SERIAL", "error", "user"),
          R("LIBRARY_MISSING", "error", "user"),
          R("BASE_TOO_OLD", "error", "user"),
          R("PLATFORM_MISMATCH", "error", "user"),
          R("APP_TOO_OLD", "error", "user"),
          R("APP_API_BREAK", "error", "user"),
          R("OS_TOO_OLD", "warning", "user"),
          R("PLANNER_INTERFACE", "error", "user"),
          R("PLANNER_DATA", "error", "user"),
          R("UPDATE_NO_SPACE", "error", "user"),
          R("UNHEALTHY", "error", "user"),
          R("INTERRUPTED", "error", "user"),
          R("INTERNAL", "error", "user"),
          R("ROLLED_BACK_BY_HAND", "info", "user"),
          R("BLOCKED", "info", "user")};
}

const std::vector<EventEntry>& Refusals() {
  static const std::vector<EventEntry> groups = Classified({
      Event("COMMAND_REFUSED", "answer",
            "A command was refused for a reason no event tells: the data of its -32600, never an event",
            Rated(true, {Text("event", "The event whose texts the reason has: a *_REFUSED type or COMMAND_REFUSED",
                              true),
                         Text("state", "current_state of robot_state; BUSY brings its own", true),
                         Text("sub_state", "current_sub_state of robot_state", true),
                         Text("event_id", "id of the event the refusal also went out as, none without one")}),
            User({{"WRONG_STATE", "info"}, {"NO_JOB", "info"}, {"CHANGED", "info"}})),
      Event("MANUAL_MOWING_REFUSED", "answer",
            "A method manual_mowing.* was refused: the data of its -32600, never an event",
            Rated(true, {Text("event", "Always MANUAL_MOWING_REFUSED", true),
                         Text("state", "current_state of robot_state; BUSY brings its own", true),
                         Text("sub_state", "current_sub_state of robot_state", true)}),
            User({{"NOT_OFFERED", "info"},
                  {"ALREADY_THERE", "info"},
                  {"BUSY", "info"},
                  {"EMERGENCY", "warning"},
                  {"HOLD", "info"},
                  {"STORAGE_NOT_WRITABLE", "error"},
                  {"NOT_MANUAL", "info"},
                  {"BLADE_HELD", "info"},
                  {"BLADE_NOT_ALLOWED", "warning"},
                  {"BLADE_TOKEN_EXPIRED", "info"}}),
            "info", "user"),
      Event("REQUEST_REFUSED", "answer",
            "The bridge refused a request over MQTT 5 before any method saw it: the data of its -32600, never an event",
            Rated(true, {Text("event", "Always REQUEST_REFUSED", true),
                         Text("state", "current_state of robot_state, empty before the first", true),
                         Text("sub_state", "current_sub_state of robot_state", true)}),
            User({{"RESPONSE_TOPIC", "error"}, {"CORRELATION_DATA", "error"}, {"AUTH_CONFIRM_NEEDED", "info"}})),
      Event("SOUND_REFUSED", "answer", "A method sound.* was refused: the data of its -32600, never an event",
            Rated(true, {Text("event", "Always SOUND_REFUSED", true)}), SoundRefusals(), "info", "user"),
      Event("CAMERA_REFUSED", "answer", "camera.stream was refused: the data of its -32600, never an event",
            Rated(true, {Text("event", "Always CAMERA_REFUSED", true)}), CameraRefusals(), "info", "user"),
      Event("EMERGENCY_IMAGE_REFUSED", "answer",
            "emergency.image was refused: the data of its -32600, never an event",
            Rated(true, {Text("event", "Always EMERGENCY_IMAGE_REFUSED", true)}), {R("PHOTO_GONE", "info", "user")},
            "info", "user"),
      Event("CAMERA_UNLOCK_REFUSED", "answer", "camera.unlock was refused: the data of its -32600, never an event",
            Rated(true, {Text("event", "Always CAMERA_UNLOCK_REFUSED", true)}), CameraUnlockRefusals(), "info", "user"),
      Event("OPENMOWER_REFUSED", "answer", "openmower.back was refused: the data of its -32600, never an event",
            Rated(true, {Text("event", "Always OPENMOWER_REFUSED", true)}), OpenMowerRefusals(), "info", "user"),
      Event("UPDATE_REFUSED", "host",
            "mowbite-host refused a method update.* or host.*: the data of its -32600 (-32602 with INVALID), never an "
            "event",
            {Text("event", "Always UPDATE_REFUSED", true), Text("reason", "Why: a fixed name in capitals", true),
             Text("message", "English text for the log", true)},
            UpdateRefusals(), "info", "user"),
      Event("AUTH_REFUSED", "host",
            "mowbite-host refused a method auth.* on mowbite/auth/request or a session topic: the data of its error "
            "(-32602 with INVALID, -32601 for a method it does not know), never an event",
            {Text("reason", "Why: a fixed name in capitals", true),
             Integer("now", "s", "The clock of the mower, unix time", true)},
            User({{"AUTH_NOT_SET", "info"},
                  {"AUTH_NOT_ARMED", "info"},
                  {"AUTH_ARMED", "info"},
                  {"AUTH_NO_WINDOW", "info"},
                  {"AUTH_NOT_YOURS", "warning"},
                  {"AUTH_REQUEST_CONFLICT", "warning"},
                  {"AUTH_NOT_AT_REST", "info"},
                  {"AUTH_QUIET_HOURS", "info"},
                  {"AUTH_FAILED", "warning"},
                  {"AUTH_THROTTLED", "warning"},
                  {"AUTH_EXPIRED", "info"},
                  {"AUTH_FULL", "info"},
                  {"AUTH_REPLAY", "warning"},
                  {"AUTH_CONFIRM_NEEDED", "info"},
                  {"ARMING_FAILED", "error"},
                  {"DISARMING_FAILED", "error"},
                  {"LOGIN_NEEDS_NEWER", "warning"},
                  {"BUSY", "info"},
                  {"INVALID", "info"}}),
            "info", "user"),
      Event("UPDATE", "host",
            "The reasons of update.status: reason in waiting_gate, last.reason and available.blocked.reason; never an "
            "event",
            {Text("reason", "Why: a fixed name in capitals", true)}, UpdateReasons(), "error", "user"),
      Event("HOST_OS", "host",
            "The reason of os in mowbite/host/status: CRASH_LOOP when the OS stays down, the reason of its halt line "
            "when halted; never an event",
            {Text("reason", "Why: a fixed name in capitals", true)},
            User({{"CRASH_LOOP", "error"},
                  {"DATA_NO_SPACE", "error"},
                  {"SCHEMA_NEWER", "error"},
                  {"DATA_ERROR", "error"},
                  {"DATA_DIR_LOCKED", "error"},
                  {"DDS_PROFILE", "error"},
                  {"PLATFORM_CONFIG", "error"}}),
            "error", "user"),
      SetupRefused(),
      SetupBlocked(),
  });
  return groups;
}

}  // namespace mowbite_api

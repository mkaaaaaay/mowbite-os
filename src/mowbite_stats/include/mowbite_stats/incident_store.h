#ifndef MOWBITE_STATS_INCIDENT_STORE_H
#define MOWBITE_STATS_INCIDENT_STORE_H

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "mowbite_journal/anonymize.h"
#include "mowbite_journal/run_index.h"
#include "mowbite_stats/incident_keeper.h"

namespace mowbite_stats {

// What the node knows at a trigger beyond the keeper: wall clock, boot, state and log lines for the manifest.
struct IncidentContext {
  // Unix s of the first trigger.
  double created_s = 0;
  std::string boot_id;
  json robot;
  json log = json::array();
  // Seals that failed so far.
  int tries = 0;
};

// What incidents.download packs: with or without the place, the window of the incident or its runs as linked.
struct ArchiveKind {
  bool location = false;
  bool full = false;
  bool operator<(const ArchiveKind& other) const {
    return std::tie(location, full) < std::tie(other.location, other.full);
  }
};

// A piece of incidents.download.
struct IncidentPiece {
  uint64_t size = 0;
  std::string data;
  std::string archive_sha256;
};

// The incidents on the disk, journal_dir/incidents/<id>/: manifest.json, timeline.jsonl once sealed, and per run of the
// journal a folder with hard links of its segments. Linking costs no space while the journal keeps a segment; once it
// removed it, the incident holds it alone. Files only, no ROS. Seal and Prepare may run on another thread than the
// rest; Remove of an incident they work on makes them fail.
class IncidentStore {
 public:
  IncidentStore(std::string journal_dir, IncidentLimits limits);

  // The incidents on the disk; one an earlier process left open is closed as it is (cut).
  std::vector<StoredIncident> Load();
  // Links the segments of each run of this boot that overlap the window of the incident, and of a run that ended
  // without its end (a CRASH trigger) its last two; runs that take less than a quarter of max_mb together go in from
  // their start, so that they can be replayed. Writes the manifest with state.
  bool Link(const Incident& incident, const IncidentContext& context, const std::vector<mowbite_journal::RunInfo>& runs,
            const std::string& state, std::string* error);
  // Every linked segment is closed or its run is over.
  bool ReadyToSeal(const Incident& incident, const std::vector<mowbite_journal::RunInfo>& runs) const;
  // Timeline of the window, sha256 and size of each file into the manifest, state done.
  bool Seal(const Incident& incident, const IncidentContext& context, std::string* error);

  std::vector<StoredIncident> Stored() const;
  std::optional<json> Manifest(const std::string& id) const;
  // The timeline of a sealed incident as written by Seal, empty before.
  json Timeline(const std::string& id) const;
  bool Remove(const std::string& id, std::string* error);
  // Removes the copies archives are made from; the next download makes them again.
  bool DropCopies(const std::string& id, std::string* error);

  // incidents.download: Prepare makes the archive of a kind once with its sha256, Piece reads from it. Without full
  // the runs are cut to the window but a crashed one; without location they have no place and a shifted date.
  bool Prepared(const std::string& id, ArchiveKind kind) const;
  bool Prepare(const std::string& id, ArchiveKind kind, std::string* error);
  bool Piece(const std::string& id, uint64_t offset, size_t size, ArchiveKind kind, IncidentPiece* piece,
             std::string* error) const;

  // Makes a Seal or Prepare that runs fail soon, and every later one.
  void Stop() { stop_ = true; }

  const std::string& dir() const { return dir_; }
  // What the copy without location replaces.
  static const mowbite_journal::AnonymizeOptions& Anonymous();

 private:
  std::string Folder(const std::string& id) const;
  bool WriteManifest(const Incident& incident, const IncidentContext& context, const std::string& state,
                     const json& runs, std::string* error) const;
  // The copy the archive of this kind is made from.
  bool MakeCopy(const std::filesystem::path& folder, const json& manifest, ArchiveKind kind, std::string* error);

  std::atomic<bool> stop_{false};
  std::string journal_dir_;
  std::string dir_;
  IncidentLimits limits_;
  mutable std::mutex mutex_;
  // Runs linked per incident with their facts for the manifest.
  std::map<std::string, json> runs_;
  // sha256 of prepared archives by id and kind.
  std::map<std::pair<std::string, ArchiveKind>, std::string> archive_sha_;
};

// sha256 of data as lower-case hex.
std::string Sha256Hex(const std::string& data);

// Unix s as ISO 8601 UTC to the second.
std::string IsoUtc(double unix_s);

}  // namespace mowbite_stats

#endif  // MOWBITE_STATS_INCIDENT_STORE_H

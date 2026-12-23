#ifndef MOWBITE_GNSS_GEODESY_H
#define MOWBITE_GNSS_GEODESY_H

#include <cmath>

namespace mowbite_gnss {

// The WGS84 ellipsoid: m and the flattening.
inline constexpr double kSemiMajorAxis = 6378137.0;
inline constexpr double kFlattening = 1.0 / 298.257223563;

// The origin of the local frame: degrees WGS84 and m.
struct Datum {
  double lat = 0;
  double lon = 0;
  double height = 0;

  bool operator==(const Datum& other) const {
    return lat == other.lat && lon == other.lon && height == other.height;
  }
};

inline bool IsValid(const Datum& datum) {
  return std::isfinite(datum.lat) && std::isfinite(datum.lon) && std::isfinite(datum.height) &&
         std::abs(datum.lat) <= 90.0 && std::abs(datum.lon) <= 180.0;
}

// In m, or m/s for a velocity. In the map, east and north are those of the UTM grid.
struct Enu {
  double east = 0;
  double north = 0;
  double up = 0;
};

// Degrees WGS84 and m above the ellipsoid.
struct Geodetic {
  double lat = 0;
  double lon = 0;
  double height = 0;
};

// The UTM zone of a place, with the wider zones around Norway and Svalbard.
int UtmZone(double lat_deg, double lon_deg);

// The frame of the map: UTM of the datum's zone, less the datum, as OpenMower, the app and Home Assistant have it
// (system.info map_frame "utm"). Its north is grid north, up to about 3 degrees off true north.
class LocalFrame {
 public:
  LocalFrame(double datum_lat_deg, double datum_lon_deg, double datum_height_m);
  explicit LocalFrame(const Datum& datum) : LocalFrame(datum.lat, datum.lon, datum.height) {
  }

  Enu ToMap(double lat_deg, double lon_deg, double height_m) const;
  // The inverse of ToMap, to well below a millimetre within some km of the datum.
  Geodetic ToGeodetic(double east, double north, double up) const;
  // A direction or velocity by true north, as receivers give it, turned into the map.
  Enu TrueToMap(double east, double north) const;
  // Radians to add to a yaw (counter-clockwise from east) by true north for the one in the map, at the datum.
  double convergence() const {
    return convergence_;
  }

 private:
  double lon0_deg_;
  double datum_height_;
  // Of the datum on the grid.
  double easting_ = 0;
  double northing_ = 0;
  double convergence_ = 0;
};

}  // namespace mowbite_gnss

#endif  // MOWBITE_GNSS_GEODESY_H

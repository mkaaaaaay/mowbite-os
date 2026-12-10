#ifndef MOWBITE_GNSS_GEODESY_H
#define MOWBITE_GNSS_GEODESY_H

#include <cmath>

namespace mowbite_gnss {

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

// Local tangent plane (east, north, up) around a datum on the WGS84 ellipsoid.
class LocalFrame {
 public:
  LocalFrame(double datum_lat_deg, double datum_lon_deg, double datum_height_m);
  explicit LocalFrame(const Datum& datum) : LocalFrame(datum.lat, datum.lon, datum.height) {
  }

  Enu ToEnu(double lat_deg, double lon_deg, double height_m) const;
  // The inverse of ToEnu, to well below a millimetre within some km of the datum.
  Geodetic ToGeodetic(double east, double north, double up) const;

 private:
  double sin_lat_, cos_lat_, sin_lon_, cos_lon_;
  double x0_, y0_, z0_;
};

}  // namespace mowbite_gnss

#endif  // MOWBITE_GNSS_GEODESY_H

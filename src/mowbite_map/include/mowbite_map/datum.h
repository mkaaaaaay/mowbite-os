// The datum: the point on the earth where the local frame of the map starts (x east, y north).
#pragma once

#include <mowbite_gnss/geodesy.h>

#include <cmath>

namespace mowbite_map {

// Its height is kept with the map but not compared: the map is flat.
using mowbite_gnss::Datum;
using mowbite_gnss::IsValid;

// How far two datums lie apart on the ground in m, flat earth: good for the few metres that matter here.
inline double DistanceM(const Datum& a, const Datum& b) {
  constexpr double kMetresPerDegree = 111320.0;
  constexpr double kPi = 3.14159265358979323846;
  const double mean_lat = (a.lat + b.lat) / 2.0 * kPi / 180.0;
  const double north = (a.lat - b.lat) * kMetresPerDegree;
  const double east = (a.lon - b.lon) * kMetresPerDegree * std::cos(mean_lat);
  return std::hypot(north, east);
}

}  // namespace mowbite_map

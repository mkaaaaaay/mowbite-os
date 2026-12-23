#include "mowbite_gnss/geodesy.h"

#include <array>
#include <cmath>
#include <cstddef>

namespace mowbite_gnss {

namespace {

constexpr double kF = kFlattening;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kScale = 0.9996;  // of UTM on the central meridian

// Transverse Mercator by the series of Krueger in the third flattening, to its fourth power: below a micrometre within
// a zone.
constexpr double kN = kF / (2.0 - kF);
constexpr double kN2 = kN * kN, kN3 = kN2 * kN, kN4 = kN3 * kN;
constexpr double kRadius = kScale * kSemiMajorAxis / (1.0 + kN) * (1.0 + kN2 / 4.0 + kN4 / 64.0);
constexpr std::array<double, 4> kForward = {
    kN / 2.0 - 2.0 / 3.0 * kN2 + 5.0 / 16.0 * kN3 + 41.0 / 180.0 * kN4,
    13.0 / 48.0 * kN2 - 3.0 / 5.0 * kN3 + 557.0 / 1440.0 * kN4,
    61.0 / 240.0 * kN3 - 103.0 / 140.0 * kN4,
    49561.0 / 161280.0 * kN4,
};
constexpr std::array<double, 4> kBack = {
    kN / 2.0 - 2.0 / 3.0 * kN2 + 37.0 / 96.0 * kN3 - 1.0 / 360.0 * kN4,
    1.0 / 48.0 * kN2 + 1.0 / 15.0 * kN3 - 437.0 / 1440.0 * kN4,
    17.0 / 480.0 * kN3 - 37.0 / 840.0 * kN4,
    4397.0 / 161280.0 * kN4,
};

double Eccentricity() {
  return std::sqrt(kF * (2.0 - kF));
}

// The tangent of the conformal latitude, from the one of the latitude.
double Conformal(double tau) {
  const double e = Eccentricity();
  const double sigma = std::sinh(e * std::atanh(e * tau / std::hypot(1.0, tau)));
  return tau * std::hypot(1.0, sigma) - sigma * std::hypot(1.0, tau);
}

struct GridPoint {
  double easting = 0;      // m from the central meridian
  double northing = 0;     // m from the equator
  double convergence = 0;  // from grid north to true north, counter-clockwise
};

GridPoint ToGrid(double lat_deg, double lon_deg, double lon0_deg) {
  const double lambda = std::remainder(lon_deg - lon0_deg, 360.0) * kDegToRad;
  const double tau = Conformal(std::tan(lat_deg * kDegToRad));
  const double xi0 = std::atan2(tau, std::cos(lambda));
  const double eta0 = std::asinh(std::sin(lambda) / std::hypot(tau, std::cos(lambda)));
  double xi = xi0, eta = eta0, p = 1.0, q = 0.0;
  for (size_t i = 0; i < kForward.size(); ++i) {
    const double k = 2.0 * static_cast<double>(i + 1);
    xi += kForward[i] * std::sin(k * xi0) * std::cosh(k * eta0);
    eta += kForward[i] * std::cos(k * xi0) * std::sinh(k * eta0);
    p += k * kForward[i] * std::cos(k * xi0) * std::cosh(k * eta0);
    q += k * kForward[i] * std::sin(k * xi0) * std::sinh(k * eta0);
  }
  return {kRadius * eta, kRadius * xi,
          std::atan2(tau * std::tan(lambda), std::hypot(1.0, tau)) + std::atan2(q, p)};
}

}  // namespace

int UtmZone(double lat_deg, double lon_deg) {
  if (lat_deg >= 56.0 && lat_deg < 64.0 && lon_deg >= 3.0 && lon_deg < 12.0) return 32;
  if (lat_deg >= 72.0 && lat_deg < 84.0 && lon_deg >= 0.0 && lon_deg < 42.0) {
    if (lon_deg < 9.0) return 31;
    if (lon_deg < 21.0) return 33;
    return lon_deg < 33.0 ? 35 : 37;
  }
  return static_cast<int>(std::floor((lon_deg + 180.0) / 6.0)) % 60 + 1;
}

LocalFrame::LocalFrame(double datum_lat_deg, double datum_lon_deg, double datum_height_m)
    : lon0_deg_(UtmZone(datum_lat_deg, datum_lon_deg) * 6.0 - 183.0), datum_height_(datum_height_m) {
  const GridPoint datum = ToGrid(datum_lat_deg, datum_lon_deg, lon0_deg_);
  easting_ = datum.easting;
  northing_ = datum.northing;
  convergence_ = datum.convergence;
}

Enu LocalFrame::ToMap(double lat_deg, double lon_deg, double height_m) const {
  const GridPoint p = ToGrid(lat_deg, lon_deg, lon0_deg_);
  return {p.easting - easting_, p.northing - northing_, height_m - datum_height_};
}

Geodetic LocalFrame::ToGeodetic(double east, double north, double up) const {
  const double xi0 = (northing_ + north) / kRadius;
  const double eta0 = (easting_ + east) / kRadius;
  double xi = xi0, eta = eta0;
  for (size_t i = 0; i < kBack.size(); ++i) {
    const double k = 2.0 * static_cast<double>(i + 1);
    xi -= kBack[i] * std::sin(k * xi0) * std::cosh(k * eta0);
    eta -= kBack[i] * std::cos(k * xi0) * std::sinh(k * eta0);
  }
  const double conformal = std::sin(xi) / std::hypot(std::sinh(eta), std::cos(xi));
  // Fixed point on the latitude; the error shrinks by more than a hundred each round.
  double tau = conformal;
  for (int i = 0; i < 8; ++i) tau += (conformal - Conformal(tau)) * std::hypot(1.0, tau) / std::hypot(1.0, conformal);
  const double lon = lon0_deg_ + std::atan2(std::sinh(eta), std::cos(xi)) / kDegToRad;
  return {std::atan(tau) / kDegToRad, std::remainder(lon, 360.0), datum_height_ + up};
}

Enu LocalFrame::TrueToMap(double east, double north) const {
  const double c = std::cos(convergence_), s = std::sin(convergence_);
  return {east * c - north * s, east * s + north * c, 0.0};
}

}  // namespace mowbite_gnss

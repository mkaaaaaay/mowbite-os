#include <gtest/gtest.h>

#include <cmath>
#include <utility>

#include "mowbite_gnss/geodesy.h"

namespace mowbite_gnss {
namespace {

constexpr double kDeg = M_PI / 180.0;

TEST(Geodesy, DatumIsOrigin) {
  LocalFrame frame(52.0, 9.0, 60.0);
  Enu p = frame.ToMap(52.0, 9.0, 60.0);
  EXPECT_NEAR(p.east, 0.0, 1e-6);
  EXPECT_NEAR(p.north, 0.0, 1e-6);
  EXPECT_NEAR(p.up, 0.0, 1e-6);
}

TEST(Geodesy, NorthAndEastMatchTheEllipsoidRadii) {
  const double lat = 52.0, a = 6378137.0, e2 = 6.69437999014e-3;
  const double s = std::sin(lat * kDeg);
  const double w = std::sqrt(1.0 - e2 * s * s);
  const double meridian_radius = a * (1.0 - e2) / (w * w * w);
  const double prime_vertical = a / w;
  LocalFrame frame(lat, 9.0, 0.0);

  Enu north = frame.ToMap(lat + 0.001, 9.0, 0.0);
  EXPECT_NEAR(north.north, 0.9996 * meridian_radius * 0.001 * kDeg, 0.01);
  EXPECT_NEAR(north.east, 0.0, 0.01);

  Enu east = frame.ToMap(lat, 9.001, 0.0);
  EXPECT_NEAR(east.east, 0.9996 * prime_vertical * std::cos(lat * kDeg) * 0.001 * kDeg, 0.01);
  EXPECT_NEAR(east.north, 0.0, 0.01);
}

TEST(Geodesy, SignsAtAllHemispheres) {
  for (double lat : {-45.0, 0.0, 60.0}) {
    for (double lon : {-120.0, 0.0, 170.0}) {
      LocalFrame frame(lat, lon, 0.0);
      Enu p = frame.ToMap(lat - 0.0005, lon - 0.0005, 0.0);
      EXPECT_LT(p.north, 0.0);
      EXPECT_LT(p.east, 0.0);
    }
  }
}

TEST(Geodesy, HeightIsUp) {
  LocalFrame frame(52.0, 9.0, 60.0);
  Enu p = frame.ToMap(52.0, 9.0, 62.5);
  EXPECT_NEAR(p.up, 2.5, 1e-6);
  EXPECT_NEAR(p.east, 0.0, 1e-6);
  EXPECT_NEAR(p.north, 0.0, 1e-6);
}

TEST(Geodesy, DistanceIsPreservedOverAGarden) {
  LocalFrame frame(52.0, 9.0, 60.0);
  Enu p = frame.ToMap(52.0003, 9.0004, 60.0);
  // Independent flat-earth estimate, within a few cm over 50 m.
  const double north = 0.0003 * 111283.0;
  const double east = 0.0004 * 111321.0 * std::cos(52.0 * kDeg);
  EXPECT_NEAR(p.north, north, 0.1);
  EXPECT_NEAR(p.east, east, 0.1);
}

struct Reference {
  double lat, lon;  // datum
  int zone;
  double to_lat, to_lon, east, north, convergence_deg;
};

// Computed with PROJ 9 (+proj=utm +ellps=WGS84), differences of easting and northing.
constexpr Reference kReferences[] = {
    {50.775, 6.084, 32, 50.7759, 6.0854, 102.632510, 96.160425, -2.25972007},
    {52.0, 9.0, 32, 52.0003, 9.0004, 27.460034, 33.366930, 0.0},
    {52.52, 13.405, 33, 52.5209, 13.4064, 97.193618, 98.001484, -1.26585940},
    {51.34, 12.37, 33, 51.3391, 12.3686, -101.086348, -96.568160, -2.05424684},
    {47.5, 14.999, 33, 47.501, 15.0004, 105.438230, 111.135719, -0.00073728},
    {-33.9, 18.4, 34, -33.901, 18.4012, 113.798591, -108.109218, 1.45083291},
    {60.39, 5.32, 32, 60.391, 5.3215, 88.811197, 106.639339, -3.20050314},
    {64.1, -21.9, 27, 64.101, -21.9018, -86.142661, 112.666624, -0.80961475},
    {-41.29, 174.78, 60, -41.2905, 174.7812, 101.907354, -52.943167, 1.46533129},
};

TEST(Geodesy, MatchesProj) {
  for (const Reference& r : kReferences) {
    EXPECT_EQ(UtmZone(r.lat, r.lon), r.zone);
    LocalFrame frame(r.lat, r.lon, 60.0);
    const Enu p = frame.ToMap(r.to_lat, r.to_lon, 60.0);
    EXPECT_NEAR(p.east, r.east, 2e-6) << r.lat;
    EXPECT_NEAR(p.north, r.north, 2e-6) << r.lat;
    EXPECT_NEAR(frame.convergence() / kDeg, r.convergence_deg, 1e-7) << r.lat;
  }
}

TEST(Geodesy, ZonesOfNorwaySvalbardAndTheDateLine) {
  EXPECT_EQ(UtmZone(60.0, 4.0), 32);
  EXPECT_EQ(UtmZone(55.9, 4.0), 31);
  EXPECT_EQ(UtmZone(64.0, 4.0), 31);
  EXPECT_EQ(UtmZone(78.0, 8.9), 31);
  EXPECT_EQ(UtmZone(78.0, 9.0), 33);
  EXPECT_EQ(UtmZone(78.0, 21.0), 35);
  EXPECT_EQ(UtmZone(78.0, 33.0), 37);
  EXPECT_EQ(UtmZone(78.0, 42.0), 38);
  EXPECT_EQ(UtmZone(0.0, -180.0), 1);
  EXPECT_EQ(UtmZone(0.0, 180.0), 1);
  EXPECT_EQ(UtmZone(0.0, 179.99), 60);
}

// A garden on the edge of a zone stays in the one of its datum.
TEST(Geodesy, NoStepAtTheEdgeOfAZone) {
  LocalFrame edge(50.0, 11.99999, 0.0);
  EXPECT_NEAR(edge.ToMap(50.0, 12.00001, 0.0).east, 1.434, 0.01);
  LocalFrame date_line(-17.0, 179.99999, 0.0);
  EXPECT_NEAR(date_line.ToMap(-17.0, -179.99999, 0.0).east, 2.13, 0.01);
}

// A short way to true north or east lies in the map where TrueToMap turns it.
TEST(Geodesy, TrueDirectionsTurnIntoTheMap) {
  for (const Reference& r : kReferences) {
    LocalFrame frame(r.lat, r.lon, 0.0);
    const Enu north = frame.ToMap(r.lat + 1e-5, r.lon, 0.0);
    const Enu north_turned = frame.TrueToMap(0.0, 2.0);
    EXPECT_NEAR(std::atan2(north.north, north.east), std::atan2(north_turned.north, north_turned.east), 1e-6);
    EXPECT_NEAR(std::hypot(north_turned.east, north_turned.north), 2.0, 1e-12);
    const Enu east = frame.ToMap(r.lat, r.lon + 1e-5, 0.0);
    const Enu east_turned = frame.TrueToMap(1.0, 0.0);
    EXPECT_NEAR(std::atan2(east.north, east.east), std::atan2(east_turned.north, east_turned.east), 1e-6);
    EXPECT_NEAR(std::atan2(east_turned.north, east_turned.east), frame.convergence(), 1e-12);
  }
}

TEST(Geodesy, ToGeodeticUndoesToMap) {
  for (const auto& [lat, lon] : {std::pair{52.0, 9.0}, std::pair{50.8, 6.1}, std::pair{-33.9, 18.4},
                                 std::pair{64.1, -21.9}, std::pair{0.0, 179.9999}}) {
    LocalFrame frame(lat, lon, 80.0);
    for (const auto& [e, n] : {std::pair{0.0, 0.0}, std::pair{35.0, -12.5}, std::pair{-900.0, 1500.0}}) {
      const Geodetic g = frame.ToGeodetic(e, n, 0.0);
      const Enu back = frame.ToMap(g.lat, g.lon, g.height);
      EXPECT_NEAR(back.east, e, 1e-6);
      EXPECT_NEAR(back.north, n, 1e-6);
      EXPECT_NEAR(back.up, 0.0, 1e-4);
    }
    const Geodetic origin = frame.ToGeodetic(0.0, 0.0, 0.0);
    EXPECT_NEAR(origin.lat, lat, 1e-9);
    EXPECT_NEAR(origin.lon, lon, 1e-9);
    EXPECT_NEAR(origin.height, 80.0, 1e-4);
  }
}

}  // namespace
}  // namespace mowbite_gnss

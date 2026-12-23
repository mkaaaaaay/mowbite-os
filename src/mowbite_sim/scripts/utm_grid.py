"""The frame of the map for the simulated receivers: UTM of the datum's zone, less the datum. By the series in the
longitude, not that of mowbite_gnss, so that the simulation finds a mistake there."""
import math

A = 6378137.0
E2 = 6.69437999014e-3
EP2 = E2 / (1.0 - E2)
SCALE = 0.9996


def meridian_arc(phi):
    """m from the equator along the ellipsoid, by Simpson's rule."""
    def radius(p):
        return A * (1.0 - E2) / (1.0 - E2 * math.sin(p) ** 2) ** 1.5
    steps = 200
    h = phi / steps
    inner = sum((4 if i % 2 else 2) * radius(i * h) for i in range(1, steps))
    return h / 3.0 * (radius(0.0) + inner + radius(phi))


class UtmGrid:
    def __init__(self, lat, lon):
        """Around the datum lat, lon (deg); none of the wider zones around Norway."""
        self.lat, self.lon = lat, lon
        self.lon0 = math.floor((lon + 180.0) / 6.0) * 6.0 - 177.0
        self.arc = meridian_arc(math.radians(lat))
        self.east0, self.north0 = self._project(lat, lon)
        # Radians from a direction by true north to the one in the map, counter-clockwise, at the datum.
        x, y = self.to_map(lat + 1e-4, lon)
        self.convergence = math.atan2(-x, y)

    def _project(self, lat, lon):
        phi, lam = math.radians(lat), math.radians(lon - self.lon0)
        s, c, t2 = math.sin(phi), math.cos(phi), math.tan(phi) ** 2
        n = A / math.sqrt(1.0 - E2 * s * s)
        g, l = EP2 * c * c, lam * c
        # From the arc of the datum on: near it the rest is short enough for Simpson's rule with one step.
        phi0 = math.radians(self.lat)
        arc = self.arc + (phi - phi0) / 6.0 * sum(
            w * A * (1.0 - E2) / (1.0 - E2 * math.sin(p) ** 2) ** 1.5
            for w, p in ((1, phi0), (4, (phi0 + phi) / 2.0), (1, phi)))
        east = n * (l + l ** 3 / 6.0 * (1.0 - t2 + g)
                    + l ** 5 / 120.0 * (5.0 - 18.0 * t2 + t2 * t2 + 14.0 * g - 58.0 * t2 * g))
        north = arc + n * math.tan(phi) * (l * l / 2.0 + l ** 4 / 24.0 * (5.0 - t2 + 9.0 * g + 4.0 * g * g)
                                           + l ** 6 / 720.0 * (61.0 - 58.0 * t2 + t2 * t2))
        return SCALE * east, SCALE * north

    def to_map(self, lat, lon):
        east, north = self._project(lat, lon)
        return east - self.east0, north - self.north0

    def to_geodetic(self, east, north):
        """(lat, lon) of a place in the map."""
        lat, lon = self.lat, self.lon
        per_lat = math.radians(1.0) * A
        per_lon = per_lat * math.cos(math.radians(self.lat))
        c, s = math.cos(self.convergence), math.sin(self.convergence)
        for _ in range(12):
            x, y = self.to_map(lat, lon)
            dx, dy = east - x, north - y
            lon += (dx * c + dy * s) / per_lon
            lat += (dy * c - dx * s) / per_lat
        return lat, lon

    def to_true(self, east, north):
        """A velocity of the map as (east, north) by true north."""
        c, s = math.cos(self.convergence), math.sin(self.convergence)
        return east * c + north * s, north * c - east * s

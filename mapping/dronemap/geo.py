"""Latitude / longitude <-> metres east / north of a datum, exactly as the UGV does it (~/UGV ugv_mission/geo.py:
equirectangular about the datum, R = 6371008.8 m), so a point on this map and the same point in a UGV mission agree.

Up is the drone's barometric altitude: metres above the take-off point.
"""
import math

import numpy as np

R_EARTH = 6371008.8


class Enu:
    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = float(lat0), float(lon0)
        self._k = R_EARTH * math.cos(math.radians(self.lat0))

    def to_xy(self, lat, lon):
        lat, lon = np.asarray(lat, dtype=np.float64), np.asarray(lon, dtype=np.float64)
        return np.radians(lon - self.lon0) * self._k, np.radians(lat - self.lat0) * R_EARTH

    def to_ll(self, x, y):
        x, y = np.asarray(x, dtype=np.float64), np.asarray(y, dtype=np.float64)
        return self.lat0 + np.degrees(y / R_EARTH), self.lon0 + np.degrees(x / self._k)

    def degrees_per_metre(self):
        """(dlat, dlon) of one metre north / east: the pixel size of a grid in EPSG:4326."""
        return math.degrees(1.0 / R_EARTH), math.degrees(1.0 / self._k)

    def as_dict(self):
        return {"lat": self.lat0, "lon": self.lon0, "model": "equirectangular", "r_earth_m": R_EARTH}


def haversine_m(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    h = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2
    return 2 * R_EARTH * math.asin(min(1.0, math.sqrt(h)))

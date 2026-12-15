"""The map's grid and its files. Row 0 is the north edge, column 0 the west edge; a cell is `res` metres square.

On the earth the grid is exactly a grid in latitude / longitude (EPSG:4326), because the map's metres are the UGV's
equirectangular metres about the datum. So the GeoTIFFs and world files written here open in QGIS (or any GIS) in
the right place, and a pixel's latitude / longitude is the one the UGV computes for the same metres.
"""
import json
import os

import numpy as np

from .geo import Enu


class Grid:
    def __init__(self, x_min, y_max, res, width, height, datum):
        self.x_min, self.y_max, self.res = float(x_min), float(y_max), float(res)
        self.width, self.height = int(width), int(height)
        self.datum = datum  # {"lat", "lon"}
        self.enu = Enu(datum["lat"], datum["lon"])

    @property
    def x_max(self):
        return self.x_min + self.width * self.res

    @property
    def y_min(self):
        return self.y_max - self.height * self.res

    def to_cell(self, x, y):
        """(row, col) of the cell containing (x, y) metres."""
        return (np.floor((self.y_max - np.asarray(y)) / self.res).astype(int),
                np.floor((np.asarray(x) - self.x_min) / self.res).astype(int))

    def cell_centre(self, row, col):
        return self.x_min + (np.asarray(col) + 0.5) * self.res, self.y_max - (np.asarray(row) + 0.5) * self.res

    def resampled(self, res):
        w, h = int(np.ceil(self.width * self.res / res)), int(np.ceil(self.height * self.res / res))
        return Grid(self.x_min, self.y_max, res, w, h, self.datum)

    def geo(self):
        """(lon of the west edge, lat of the north edge, degrees per pixel east, degrees per pixel north)."""
        lat, lon = self.enu.to_ll(self.x_min, self.y_max)
        dlat, dlon = self.enu.degrees_per_metre()
        return float(lon), float(lat), dlon * self.res, dlat * self.res

    def as_dict(self):
        lon0, lat0, dlon, dlat = self.geo()
        return {"x_min": self.x_min, "y_max": self.y_max, "x_max": self.x_max, "y_min": self.y_min, "res": self.res,
                "width": self.width, "height": self.height, "datum": self.datum,
                "frame": "metres east (x) and north (y) of the datum, equirectangular (as the UGV's ugv_mission); "
                         "z = metres above the drone's take-off point",
                "rows": "row 0 = north edge, column 0 = west edge",
                "epsg4326": {"west_lon": lon0, "north_lat": lat0, "deg_per_px_lon": dlon, "deg_per_px_lat": dlat}}

    def save(self, path):
        with open(path, "w") as fh:
            json.dump(self.as_dict(), fh, indent=1)

    @staticmethod
    def load(path):
        d = json.load(open(path))
        return Grid(d["x_min"], d["y_max"], d["res"], d["width"], d["height"], d["datum"])


def write_geotiff(path, arr, grid, nodata=None):
    """A GeoTIFF in EPSG:4326 (tifffile; geographic, pixel is area)."""
    import tifffile
    lon0, lat0, dlon, dlat = grid.geo()
    keys = [1, 1, 0, 4, 1024, 0, 1, 2, 1025, 0, 1, 1, 2048, 0, 1, 4326, 2054, 0, 1, 9102]
    tags = [(33550, "d", 3, (dlon, dlat, 0.0), False),
            (33922, "d", 6, (0.0, 0.0, 0.0, lon0, lat0, 0.0), False),
            (34735, "H", len(keys), keys, False)]
    if nodata is not None:
        tags.append((42113, "s", 0, str(nodata), False))
    photometric = "rgb" if arr.ndim == 3 and arr.shape[2] in (3, 4) else "minisblack"
    extrasamples = ["unassalpha"] if arr.ndim == 3 and arr.shape[2] == 4 else None
    tifffile.imwrite(path, arr, photometric=photometric, extrasamples=extrasamples, compression="zlib",
                     extratags=tags)


def write_world_file(image_path, grid):
    """image.pgw / .jgw + .prj: the PNG or JPEG opens in a GIS in the right place (EPSG:4326)."""
    lon0, lat0, dlon, dlat = grid.geo()
    base, ext = os.path.splitext(image_path)
    wext = {".png": ".pgw", ".jpg": ".jgw", ".jpeg": ".jgw"}[ext.lower()]
    with open(base + wext, "w") as fh:  # the CENTRE of the top-left pixel
        fh.write(f"{dlon!r}\n0.0\n0.0\n{-dlat!r}\n{lon0 + dlon / 2!r}\n{lat0 - dlat / 2!r}\n")
    with open(base + ".prj", "w") as fh:
        fh.write('GEOGCS["WGS 84",DATUM["WGS_1984",SPHEROID["WGS 84",6378137,298.257223563]],'
                 'PRIMEM["Greenwich",0],UNIT["degree",0.0174532925199433]]')


def preview(img, max_side=2000):
    """A smaller copy for the report (any H x W [x C] array)."""
    import cv2
    h, w = img.shape[:2]
    s = max_side / max(h, w)
    if s >= 1:
        return img
    return cv2.resize(img, (round(w * s), round(h * s)), interpolation=cv2.INTER_AREA)


def colorize(values, lo, hi, cmap="turbo"):
    """Float array -> RGB uint8 (NaN black)."""
    import cv2
    v = np.clip((np.nan_to_num(values, nan=lo) - lo) / max(hi - lo, 1e-9), 0, 1)
    rgb = cv2.applyColorMap((v * 255).astype(np.uint8), {"turbo": cv2.COLORMAP_TURBO,
                                                         "viridis": cv2.COLORMAP_VIRIDIS}[cmap])[:, :, ::-1]
    rgb = rgb.copy()
    rgb[~np.isfinite(values)] = 0
    return rgb


def hillshade(z, res, azimuth=315.0, altitude=45.0):
    zz = np.nan_to_num(z, nan=np.nanmedian(z) if np.isfinite(z).any() else 0.0)
    gy, gx = np.gradient(zz, res)
    slope = np.arctan(np.hypot(gx, gy))
    aspect = np.arctan2(-gx, gy)
    az, alt = np.radians(azimuth), np.radians(altitude)
    hs = np.sin(alt) * np.cos(slope) + np.cos(alt) * np.sin(slope) * np.cos(az - aspect)
    return np.clip(hs, 0, 1)

"""Distances on the map."""
import math


def distance(lat1, lon1, lat2, lon2):
    """Metres between two points; equirectangular, fine over a few km."""
    r = 6371000.0
    return math.hypot(math.radians(lat2 - lat1) * r,
                      math.radians(lon2 - lon1) * r * math.cos(math.radians((lat1 + lat2) / 2)))

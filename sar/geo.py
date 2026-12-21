"""Camera pixel -> ground position for the search drone.

geo_int() is fw/geo.h step for step (same integer operations, C's truncating division), so
the firmware's answers can be checked exactly; geo_float() is the same geometry in floating
point on a spherical earth, the yardstick for how far the integer version may stray.
fw/geo.h's header comment explains the geometry and the units.
"""
import math

GEO_MAX_RANGE = 10
GEO_MAX_LAT_E7 = 800000000
SIN_TAB = [round(math.sin(math.radians(d)) * 16384) for d in range(91)]
M_PER_E7_LAT = 0.0111319490793          # metres per 1e-7 degree of latitude (WGS84 equator)


def tdiv(a, b):
    """C's integer division: truncates towards zero."""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q


def sin_cd(c):
    s = 1
    c %= 36000                           # Python's % is already >= 0 for a positive modulus
    if c >= 18000:
        c -= 18000
        s = -1
    if c > 9000:
        c = 18000 - c
    d = tdiv(c, 100)
    f = c - d * 100
    v = SIN_TAB[d]
    if f:
        v += tdiv((SIN_TAB[d + 1] - v) * f, 100)
    return s * v


def cos_cd(c):
    return sin_cd(c + 9000)


def inv_cos(lat):
    return tdiv(1 << 28, cos_cd(tdiv(abs(lat), 100000)))


def mm_to_lat(mm):
    return (mm * 5887) >> 16


def i32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v & 0x80000000 else v


def geo_int(lat, lon, alt_mm, hdg_cd, pitch_cd, tan_half_q14, u2, v2):
    """fw/geo.h geo_project: (lat, lon) in 1e-7 degrees, or None for no fix."""
    if alt_mm <= 0 or lat > GEO_MAX_LAT_E7 or lat < -GEO_MAX_LAT_E7:
        return None
    xn = tdiv((u2 - 160) * tan_half_q14, 160)
    yn = tdiv((v2 - 120) * tan_half_q14, 160)
    s, c = sin_cd(pitch_cd), cos_cd(pitch_cd)
    fw = c - ((yn * s) >> 14)
    dn = s + ((yn * c) >> 14)
    if dn <= 0:
        return None
    if abs(fw) > GEO_MAX_RANGE * dn or abs(xn) > GEO_MAX_RANGE * dn:
        return None
    rf, rr = tdiv(fw << 14, dn), tdiv(xn << 14, dn)
    f_mm = (alt_mm * rf) >> 14
    r_mm = (alt_mm * rr) >> 14
    sh, ch = sin_cd(hdg_cd), cos_cd(hdg_cd)
    north = i32((f_mm * ch - r_mm * sh) >> 14)
    east = i32((f_mm * sh + r_mm * ch) >> 14)
    return lat + i32(mm_to_lat(north)), lon + i32((i32(mm_to_lat(east)) * inv_cos(lat)) >> 14)


def tan_half_q14(hfov_deg):
    return round(math.tan(math.radians(hfov_deg / 2)) * 16384)


def offset_float(alt_m, hdg_deg, pitch_deg, hfov_deg, u2, v2):
    """North and east metres from the drone to where the pixel's ray meets flat ground."""
    t = math.tan(math.radians(hfov_deg / 2))
    xn = (u2 - 160) / 160 * t
    yn = (v2 - 120) / 160 * t
    p = math.radians(pitch_deg)
    fw = math.cos(p) - yn * math.sin(p)
    dn = math.sin(p) + yn * math.cos(p)
    if dn <= 0:
        return None
    f, r = alt_m * fw / dn, alt_m * xn / dn
    h = math.radians(hdg_deg)
    return f * math.cos(h) - r * math.sin(h), f * math.sin(h) + r * math.cos(h)


def geo_float(lat_deg, lon_deg, alt_m, hdg_deg, pitch_deg, hfov_deg, u2, v2):
    """(lat, lon) in degrees on a spherical earth of the WGS84 equatorial radius."""
    o = offset_float(alt_m, hdg_deg, pitch_deg, hfov_deg, u2, v2)
    if o is None:
        return None
    n, e = o
    r = 6378137.0
    lat = lat_deg + math.degrees(n / r)
    lon = lon_deg + math.degrees(e / (r * math.cos(math.radians(lat_deg))))
    return lat, lon


def dist_m(lat1, lon1, lat2, lon2):
    """Metres between two points (degrees), equirectangular: fine at search scales."""
    r = 6378137.0
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    y = math.radians(lat2 - lat1)
    return r * math.hypot(x, y)

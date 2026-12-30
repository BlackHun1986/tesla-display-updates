#!/usr/bin/env python3
"""
Download & compile Korean National Speed Camera DB (전국무인교통단속카메라표준데이터)
from 공공데이터포털 (https://www.data.go.kr/data/15028200/standard.do)
into self-contained, versioned binary blobs:
  - cameras_db.bin    (Format v2, backward compatible with firmware <= v2.11)
  - cameras_db_v3.bin (Format v3, with per-camera travelBearing, dirConf, and approach polylines)

Binary format v3:
  Header (48 bytes, little-endian):
    [0..31]  Same 32-byte header as v2, with formatVersion=3, headerSize=48, gridOffset=48
    [32..35] polyIndexOffset (uint32): offset to blockBase[numBlocks] (uint32) + relOff[N] (uint16)
    [36..39] polyDataOffset  (uint32): offset to packed int8 (dx2m, dy2m) delta pairs
    [40..43] totalSize       (uint32): exact total blob length in bytes
    [44..47] reserved        (uint32): 0
  CRC32 covers [gridOffset .. totalSize).
  Records (16 bytes each, packed):
    int32  latE6
    int32  lonE6
    uint8  limitKmh
    uint8  type         (1=과속, 2=신호/과속, 3=구간시점, 4=구간종점, 5=다기능)
    uint8  travelBearing (v3: 0..255 => 0..360 deg, step 360/256; v2: dirFlag 0..3)
    uint8  flags        (bit0=어린이보호구역, bits1..2=dirConf 0/1/2, bit3=POLY_BIDIR, bits4..7=polyPts 0..15)
    uint16 partnerIdx   (0xFFFF if none)
    uint16 sectionLenM  (section length in meters, 0 if N/A)

Usage:
  python3 fetch_and_build_cameras.py [--fetch] [--raw PATH] [--osm-pbf PATH] [--out-dir DIR] [--no-header] [--update-manifest PATH]
"""
import argparse
import collections
import datetime
import json
import math
import os
import re
import struct
import time
import urllib.parse
import urllib.request
import zlib

SOURCE_URL = "https://www.data.go.kr/data/15028200/standard.do"
DATASET_DATE = 20261209  # From data.go.kr Schema.org dateModified

GRID_LAT_MIN = 33.0
GRID_LAT_STEP = 0.1
GRID_ROWS = 60   # 33.0 .. 39.0
GRID_LON_MIN = 124.5
GRID_LON_STEP = 0.1
GRID_COLS = 80   # 124.5 .. 132.5

CAM_TYPE_SPEED         = 1  # 과속
CAM_TYPE_SIGNAL_SPEED  = 2  # 신호/과속
CAM_TYPE_SECTION_START = 3  # 구간단속 시점
CAM_TYPE_SECTION_END   = 4  # 구간단속 종점
CAM_TYPE_MULTI_SPEED   = 5  # 다기능/과속

CAM_DIR_NONE = 0
CAM_DIR_LOW  = 1
CAM_DIR_HIGH = 2

CAM_FLAG_SCHOOL_ZONE = 0x01
CAM_FLAG_POLY_BIDIR  = 0x08

SLOT_SIZE_BYTES = 0xC0000  # 768 KB (786,432 bytes)
MAX_V3_BYTES    = 755_000  # Keep >31 KB headroom for future weekly growth

SKIP_HW = {
    "footway", "path", "steps", "cycleway", "pedestrian", "track",
    "corridor", "bridleway", "construction", "proposed", "platform",
    "elevator", "via_ferrata", "raceway", "service",
}
HW_PRIORITY = {
    "motorway": 0, "motorway_link": 1, "trunk": 1, "trunk_link": 2,
    "primary": 2, "primary_link": 3, "secondary": 3, "secondary_link": 4,
    "tertiary": 4, "tertiary_link": 5, "unclassified": 6, "residential": 7,
}
WEAK_SIDO = {
    "경상남도", "전라남도", "광주광역시", "전남광주통합특별시", "충청남도",
}

HEADERS = {
    "Referer": SOURCE_URL,
    "X-Requested-With": "XMLHttpRequest",
    "Accept": "application/json, text/javascript, */*; q=0.01",
    "User-Agent": "Mozilla/5.0",
}

def fetch_json(url):
    req = urllib.request.Request(url, headers=HEADERS)
    with urllib.request.urlopen(req, timeout=60) as resp:
        return json.loads(resp.read().decode("utf-8"))

def download_raw(raw_path):
    d = os.path.dirname(raw_path)
    if d:
        os.makedirs(d, exist_ok=True)
    meta = fetch_json("https://www.data.go.kr/download/columList.json?pk=15028200&ext=JSON")
    total = meta["totalCount"]
    svc_table = meta["tableVO"]["svcTableNm"]
    cols = meta["tableVO"]["colNmList"]
    per_page = 10000
    pages = (total + per_page - 1) // per_page
    print(f"[fetch] totalCount={total}, svcTable={svc_table}, pages={pages}")
    all_rows = []
    for page in range(1, pages + 1):
        params = [
            ("publicDataPk", "15028200"),
            ("totalCount", str(total)),
            ("svcTableNm", svc_table),
            ("perPage", str(per_page)),
            ("page", str(page)),
        ]
        for c in cols:
            params.append(("colNmList", c))
        url = "https://www.data.go.kr/download/standard.json?" + urllib.parse.urlencode(params)
        rows = fetch_json(url)
        print(f"[fetch] page {page}/{pages}: {len(rows)} rows")
        all_rows.extend(rows)
    with open(raw_path, "w", encoding="utf-8") as f:
        json.dump({"meta": {"totalCount": total, "source": SOURCE_URL, "dateModified": DATASET_DATE}, "rows": all_rows}, f, ensure_ascii=False)
    print(f"[fetch] saved {len(all_rows)} rows to {raw_path}")

def parse_float(v):
    if v is None:
        return None
    s = str(v).strip()
    if not s:
        return None
    try:
        x = float(s)
        if math.isnan(x) or math.isinf(x):
            return None
        return x
    except ValueError:
        return None

def parse_int(v):
    if v is None:
        return 0
    s = str(v).strip()
    if not s:
        return 0
    try:
        return int(float(s))
    except ValueError:
        return 0

def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(min(1.0, math.sqrt(a)))

def flat_dist_brg(lat1, lon1, lat2, lon2):
    cos_lat = math.cos(math.radians(lat1))
    dy = (lat2 - lat1) * 111320.0
    dx = (lon2 - lon1) * 111320.0 * cos_lat
    d = math.hypot(dx, dy)
    b = math.degrees(math.atan2(dx, dy)) % 360.0
    return d, b

def adiff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)

def norm_name(n):
    return re.sub(r"\s+", "", n or "")

def parse_section_len_m(v):
    x = parse_float(v)
    if x is None or x <= 0:
        return 0
    m = int(round(x * 1000.0)) if x < 100.0 else int(round(x))
    return min(65535, max(0, m))

def classify_record(r):
    se = str(r.get("REGLT_SE", "")).strip()
    sctn = str(r.get("REGLT_SCTN_LC_SE", "")).strip()
    spd = parse_int(r.get("LMTT_VE", 0))

    if se in ("3", "03", "4", "04"):
        return None
    if spd < 20 or spd > 120:
        return None

    if sctn in ("1", "01"):
        ctype = CAM_TYPE_SECTION_START
    elif sctn in ("2", "02"):
        ctype = CAM_TYPE_SECTION_END
    elif se in ("1", "01"):
        ctype = CAM_TYPE_SPEED
    elif se in ("2", "02", "01+02", "1+2"):
        ctype = CAM_TYPE_SIGNAL_SPEED
    elif se == "99":
        ctype = CAM_TYPE_MULTI_SPEED
    else:
        return None

    drc = str(r.get("ROAD_ROUTE_DRC", "")).strip().lstrip("0")
    dir_flag = int(drc) if drc in ("1", "2", "3") else 0
    prtc = str(r.get("PRTCAREA_TYPE", "")).strip().lstrip("0")
    flags = CAM_FLAG_SCHOOL_ZONE if prtc == "2" else 0
    sctn_len_m = parse_section_len_m(r.get("OVRSPD_REGLT_SCTN_LT")) if ctype in (CAM_TYPE_SECTION_START, CAM_TYPE_SECTION_END) else 0
    road_nm = str(r.get("ROAD_ROUTE_NM", "")).strip()
    road_no = str(r.get("ROAD_ROUTE_NO", "")).strip()
    itlpc = str(r.get("ITLPC", "")).strip()
    sido = str(r.get("CTPRVN_NM", "")).strip()
    road_knd = str(r.get("ROAD_KND", "")).strip()
    return (spd, ctype, dir_flag, flags, sctn_len_m, road_nm, road_no, itlpc, sido, road_knd)

def detect_dataset_date(fallback_date):
    try:
        req = urllib.request.Request(SOURCE_URL, headers={"User-Agent": "Mozilla/5.0"})
        with urllib.request.urlopen(req, timeout=20) as resp:
            html = resp.read().decode("utf-8", "ignore")
        m = re.search(r'"dateModified"\s*:\s*"(\d{4})-(\d{2})-(\d{2})"', html)
        if m:
            d = int(m.group(1) + m.group(2) + m.group(3))
            print(f"[fetch] detected data.go.kr dateModified={d}")
            return d
    except Exception as e:
        print(f"[fetch] dateModified detect fallback ({e})")
    return fallback_date


# ===================== OSM Road Graph & Approach Polyline Builder =====================

OSM_CELL = 0.005

def load_osm_road_graph(pbf_path):
    import osmium
    t0 = time.time()
    grid = collections.defaultdict(list)
    adj = collections.defaultdict(list)

    class RoadHandler(osmium.SimpleHandler):
        def __init__(self):
            super().__init__()
            self.way_count = 0
            self.seg_count = 0

        def way(self, w):
            hw = w.tags.get("highway")
            if not hw or hw in SKIP_HW:
                return
            pts = []
            for nd in w.nodes:
                if nd.location.valid():
                    pts.append((nd.location.lat, nd.location.lon, nd.ref))
            if len(pts) < 2:
                return
            self.way_count += 1
            oneway = w.tags.get("oneway", "")
            ow = 0
            if oneway in ("yes", "true", "1") or hw in ("motorway", "motorway_link"):
                ow = 1
            elif oneway == "-1":
                ow = -1
            nname = norm_name(w.tags.get("name", ""))
            wid = w.id
            for i in range(len(pts) - 1):
                a = pts[i]; b = pts[i + 1]
                if a[0] == b[0] and a[1] == b[1]:
                    continue
                d, brg = flat_dist_brg(a[0], a[1], b[0], b[1])
                if d < 0.5:
                    continue
                seg = (a[0], a[1], b[0], b[1], a[2], b[2], d, brg, nname, hw, ow, wid)
                mlat = (a[0] + b[0]) * 0.5
                mlon = (a[1] + b[1]) * 0.5
                grid[(int(mlat / OSM_CELL), int(mlon / OSM_CELL))].append(seg)
                # Edge direction: 0=both, +1=legal forward, -1=illegal forward (only legal backward)
                adj[a[2]].append((b[2], b[0], b[1], d, brg, nname, hw, 1 if ow == 1 else (-1 if ow == -1 else 0)))
                rev_brg = (brg + 180.0) % 360.0
                adj[b[2]].append((a[2], a[0], a[1], d, rev_brg, nname, hw, -1 if ow == 1 else (1 if ow == -1 else 0)))
                self.seg_count += 1

    h = RoadHandler()
    h.apply_file(pbf_path, locations=True)
    print(f"[osm] parsed {pbf_path} in {time.time()-t0:.1f}s: {h.way_count} ways, {h.seg_count} segs, {len(adj)} nodes")
    return grid, adj


def seg_geo(lat, lon, s):
    kx = 111320.0 * math.cos(math.radians(lat))
    ky = 111320.0
    px, py = lon * kx, lat * ky
    ax, ay = s[1] * kx, s[0] * ky
    bx, by = s[3] * kx, s[2] * ky
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 <= 0.0:
        return None
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    qx, qy = ax + t * dx, ay + t * dy
    d = math.hypot(px - qx, py - qy)
    cross = dx * (py - ay) - dy * (px - ax)
    qlat = s[0] + t * (s[2] - s[0])
    qlon = s[1] + t * (s[3] - s[1])
    return d, cross, t, qlat, qlon


def walk_road(adj, start_lat, start_lon, first_nid, first_lat, first_lon,
              walk_brg, road_name, road_hw, target_m, walk_against_traffic=True):
    """Walk along OSM road graph up to target_m meters from (start_lat, start_lon) toward first_nid."""
    pts = [(start_lat, start_lon)]
    d0, b0 = flat_dist_brg(start_lat, start_lon, first_lat, first_lon)
    if d0 >= target_m:
        frac = target_m / d0
        pts.append((start_lat + frac * (first_lat - start_lat), start_lon + frac * (first_lon - start_lon)))
        return pts
    if d0 > 0.5:
        pts.append((first_lat, first_lon))
        cur_brg = b0
    else:
        cur_brg = walk_brg
    traveled = d0
    cur_nid = first_nid
    cur_lat, cur_lon = first_lat, first_lon
    visited = {first_nid}

    for _ in range(60):
        if traveled >= target_m:
            break
        edges = adj.get(cur_nid)
        if not edges:
            break
        best = None
        best_score = 1e9
        for (nnid, nlat, nlon, elen, ebrg, ename, ehw, eow) in edges:
            if nnid in visited:
                continue
            # If walking against traffic (upstream from camera), we need traffic flowing nnid -> cur_nid,
            # which means edge cur_nid -> nnid has eow in (0, -1) (NOT +1).
            # If walking with traffic (downstream), we need eow in (0, +1) (NOT -1).
            if walk_against_traffic and eow == 1:
                continue
            if not walk_against_traffic and eow == -1:
                continue
            turn = adiff(ebrg, cur_brg)
            if turn > 65.0:
                continue
            score = turn
            if road_name and ename == road_name:
                score -= 20.0
            if ehw == road_hw:
                score -= 8.0
            if score < best_score:
                best_score = score
                best = (nnid, nlat, nlon, elen, ebrg)
        if best is None:
            break
        nnid, nlat, nlon, elen, ebrg = best
        if traveled + elen >= target_m:
            rem = target_m - traveled
            frac = rem / max(elen, 1e-6)
            pts.append((cur_lat + frac * (nlat - cur_lat), cur_lon + frac * (nlon - cur_lon)))
            traveled = target_m
            break
        pts.append((nlat, nlon))
        visited.add(nnid)
        traveled += elen
        cur_nid, cur_lat, cur_lon, cur_brg = nnid, nlat, nlon, ebrg
    return pts


def dp_simplify_xy(pts_xy, eps):
    if len(pts_xy) <= 2:
        return pts_xy
    ax, ay = pts_xy[0]
    bx, by = pts_xy[-1]
    dx, dy = bx - ax, by - ay
    L = math.hypot(dx, dy)
    max_d = -1.0
    max_i = 0
    for i in range(1, len(pts_xy) - 1):
        px, py = pts_xy[i]
        if L < 1e-6:
            d = math.hypot(px - ax, py - ay)
        else:
            d = abs(dx * (py - ay) - dy * (px - ax)) / L
        if d > max_d:
            max_d = d
            max_i = i
    if max_d > eps:
        left = dp_simplify_xy(pts_xy[:max_i + 1], eps)
        right = dp_simplify_xy(pts_xy[max_i:], eps)
        return left[:-1] + right
    return [pts_xy[0], pts_xy[-1]]


def encode_poly_deltas(cam_lat, cam_lon, latlon_pts, max_pts=5, eps=5.5):
    """Convert lat/lon polyline to packed int8 (dx2m, dy2m) delta pairs relative to camera."""
    if len(latlon_pts) < 2:
        return b"", 0
    cos_lat = math.cos(math.radians(cam_lat))
    xy = [((lo - cam_lon) * 111320.0 * cos_lat, (la - cam_lat) * 111320.0) for (la, lo) in latlon_pts]

    # Increase tolerance until point count <= max_pts
    cur_eps = eps
    simp = dp_simplify_xy(xy, cur_eps)
    while len(simp) > max_pts and cur_eps < 40.0:
        cur_eps *= 1.35
        simp = dp_simplify_xy(xy, cur_eps)
    if len(simp) > max_pts:
        # Uniform subsample keeping endpoints
        idxs = [int(round(i * (len(simp) - 1) / (max_pts - 1))) for i in range(max_pts)]
        simp = [simp[i] for i in idxs]

    # Ensure each delta step fits in int8 * 2m ([-240m, +240m])
    subdivided = [simp[0]]
    px, py = 0.0, 0.0  # camera origin
    for (nx, ny) in simp:
        dx, dy = nx - px, ny - py
        max_step = max(abs(dx), abs(dy))
        if max_step > 240.0:
            segs = int(math.ceil(max_step / 220.0))
            for k in range(1, segs + 1):
                subdivided.append((px + dx * k / segs, py + dy * k / segs))
        else:
            if not (nx == subdivided[-1][0] and ny == subdivided[-1][1]):
                subdivided.append((nx, ny))
        px, py = nx, ny

    if len(subdivided) > 15:
        subdivided = subdivided[:15]
    if len(subdivided) < 2:
        return b"", 0

    out = bytearray()
    cx, cy = 0, 0  # in 2m units
    for (x, y) in subdivided:
        tx = int(round(x / 2.0))
        ty = int(round(y / 2.0))
        ddx = max(-127, min(127, tx - cx))
        ddy = max(-127, min(127, ty - cy))
        out += struct.pack("<bb", ddx, ddy)
        cx += ddx
        cy += ddy
    return bytes(out), len(subdivided)


def enrich_records_v3(records, grid, adj):
    """Compute travelBearing, dirConf, and approach polylines for all records."""
    t0 = time.time()
    stats = collections.Counter()
    candidates_poly = []  # (priority_tuple, rec_idx, poly_bytes, n_pts, is_bidir)

    for idx, rec in enumerate(records):
        rec["travel_brg_u8"] = 0
        rec["dir_conf"] = CAM_DIR_NONE
        rec["poly_bytes"] = b""
        rec["poly_pts"] = 0
        rec["poly_bidir"] = False

        # Section cameras keep unknown direction & no polyline
        if rec["ctype"] in (CAM_TYPE_SECTION_START, CAM_TYPE_SECTION_END):
            stats["section_unknown"] += 1
            continue

        lat, lon = rec["lat"], rec["lon"]
        rn = norm_name(rec["road_nm"])
        r0 = int(lat / OSM_CELL)
        c0 = int(lon / OSM_CELL)
        cands = []
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                for s in grid.get((r0 + dr, c0 + dc), ()):
                    g = seg_geo(lat, lon, s)
                    if g and g[0] <= 55.0:
                        cands.append((g, s))
        if not cands:
            stats["no_osm_road"] += 1
            continue

        named = [c for c in cands if rn and c[1][8] == rn]
        pool = named if named else [c for c in cands if c[0][0] <= 35.0]
        if not pool:
            stats["no_osm_road"] += 1
            continue

        (d, cross, t, qlat, qlon), s = min(pool, key=lambda c: c[0][0])
        wb = s[7]
        ow = s[10]
        hw = s[9]
        sname = s[8]

        # Determine bearing & confidence (skip dirFlag == 3 양방향)
        travel_brg = None
        dir_conf = CAM_DIR_NONE

        if rec["dir_flag"] == 3 or hw == "service":
            stats["dir3_unknown"] += 1
        else:
            # 1) Unambiguous OSM oneway carriageway (94.5% verified)
            if ow != 0 and d <= 20.0:
                ow_brg = wb if ow == 1 else (wb + 180.0) % 360.0
                opp = any(
                    c[1][10] != 0
                    and adiff((c[1][7] if c[1][10] == 1 else (c[1][7] + 180.0) % 360.0), ow_brg) > 130.0
                    and c[0][0] <= 25.0
                    for c in cands
                )
                if not opp:
                    travel_brg = ow_brg
                    dir_conf = CAM_DIR_HIGH
                    stats["high_oneway"] += 1

            # 2) Side-of-road offset (right side of travel direction)
            if dir_conf == CAM_DIR_NONE:
                weak = (rec["sido"] in WEAK_SIDO) or (rec["road_knd"] == "군도")
                side_brg = wb if cross < 0.0 else (wb + 180.0) % 360.0
                if not weak and 5.0 <= d <= 35.0:
                    travel_brg = side_brg
                    dir_conf = CAM_DIR_HIGH
                    stats["high_offset"] += 1
                elif not weak and 3.0 <= d < 5.0:
                    travel_brg = side_brg
                    dir_conf = CAM_DIR_LOW
                    stats["low_offset"] += 1
                else:
                    stats["unknown_offset_or_weak"] += 1

        if travel_brg is not None and dir_conf != CAM_DIR_NONE:
            rec["travel_brg_u8"] = int(round((travel_brg % 360.0) * 256.0 / 360.0)) & 0xFF
            rec["dir_conf"] = dir_conf

        if travel_brg is not None and dir_conf == CAM_DIR_HIGH:
            # Trace 1-way upstream approach polyline (~450 m opposite to travel_brg)
            back_brg = (travel_brg + 180.0) % 360.0
            if adiff(back_brg, wb) < 90.0:
                first_nid, first_lat, first_lon = s[5], s[2], s[3]
            else:
                first_nid, first_lat, first_lon = s[4], s[0], s[1]
            pts = walk_road(adj, qlat, qlon, first_nid, first_lat, first_lon,
                            back_brg, sname or rn, hw, target_m=450.0, walk_against_traffic=True)
            pbytes, npts = encode_poly_deltas(lat, lon, pts, max_pts=5, eps=5.5)
            if npts >= 2:
                prio = (0, HW_PRIORITY.get(hw, 8), idx)
                candidates_poly.append((prio, idx, pbytes, npts, False))
        elif d <= 30.0:
            # Bidirectional corridor polyline (±350 m) for LOW-confidence & UNKNOWN point cameras
            pts_a = walk_road(adj, qlat, qlon, s[4], s[0], s[1],
                              (wb + 180.0) % 360.0, sname or rn, hw, target_m=350.0, walk_against_traffic=True)
            pts_b = walk_road(adj, qlat, qlon, s[5], s[2], s[3],
                              wb, sname or rn, hw, target_m=350.0, walk_against_traffic=False)
            combined = list(reversed(pts_a[1:])) + [(qlat, qlon)] + pts_b[1:]
            pbytes, npts = encode_poly_deltas(lat, lon, combined, max_pts=5, eps=6.5)
            if npts >= 2:
                prio = (1 if dir_conf == CAM_DIR_LOW else 2, HW_PRIORITY.get(hw, 8), idx)
                candidates_poly.append((prio, idx, pbytes, npts, True))

    # Pack polylines up to MAX_V3_BYTES budget
    num_recs = len(records)
    num_blocks = (num_recs + 255) // 256
    base_v3_size = (
        48  # header
        + (GRID_ROWS * GRID_COLS + 1) * 4  # grid
        + num_recs * 16  # records
        + num_blocks * 4  # blockBase
        + num_recs * 2  # relOff
    )
    poly_budget = MAX_V3_BYTES - base_v3_size
    candidates_poly.sort(key=lambda x: x[0])

    used_poly_bytes = 0
    poly_kept = collections.Counter()
    for (prio, idx, pbytes, npts, is_bidir) in candidates_poly:
        if used_poly_bytes + len(pbytes) > poly_budget:
            poly_kept["dropped_budget"] += 1
            continue
        records[idx]["poly_bytes"] = pbytes
        records[idx]["poly_pts"] = npts
        records[idx]["poly_bidir"] = is_bidir
        used_poly_bytes += len(pbytes)
        tier = "high" if prio[0] == 0 else ("low" if prio[0] == 1 else "bidir")
        poly_kept[tier] += 1

    print(f"[v3] enriched {num_recs} cams in {time.time()-t0:.1f}s")
    print(f"[v3] dir stats: {dict(stats)}")
    print(f"[v3] poly stats: {dict(poly_kept)} | used={used_poly_bytes}/{poly_budget} B")
    return stats, poly_kept



PARTITION_SIZE_BYTES = 0x180000  # 1.5 MB full camdb partition
MAX_V4_BYTES         = 1_530_000 # Keep >42 KB headroom in 1.5 MB partition

CORRIDOR_META_BRIDGE    = 0x10
CORRIDOR_META_TUNNEL    = 0x20
CORRIDOR_META_ONEWAY    = 0x40
CORRIDOR_META_TRUNCATED = 0x80

SKIP_SERVICE_SUBTYPES = {"parking_aisle", "driveway", "alley", "emergency_access", "drive-through"}

def load_osm_road_graph_v4(pbf_path):
    """Parse OSM roads including bridge/tunnel/layer/ref and eligible service ways."""
    import osmium
    t0 = time.time()
    grid = collections.defaultdict(list)
    adj = collections.defaultdict(list)

    class RoadHandlerV4(osmium.SimpleHandler):
        def __init__(self):
            super().__init__()
            self.way_count = 0
            self.seg_count = 0

        def way(self, w):
            hw = w.tags.get("highway")
            if not hw:
                return
            if hw in SKIP_HW:
                if hw == "service":
                    svc = w.tags.get("service", "")
                    if svc in SKIP_SERVICE_SUBTYPES:
                        return
                else:
                    return
            pts = []
            for nd in w.nodes:
                if nd.location.valid():
                    pts.append((nd.location.lat, nd.location.lon, nd.ref))
            if len(pts) < 2:
                return
            self.way_count += 1
            oneway = w.tags.get("oneway", "")
            junc = w.tags.get("junction", "")
            ow = 0
            if oneway in ("yes", "true", "1") or hw in ("motorway", "motorway_link") or junc == "roundabout":
                ow = 1
            elif oneway == "-1":
                ow = -1
            is_bridge = w.tags.get("bridge", "") not in ("", "no")
            is_tunnel = w.tags.get("tunnel", "") not in ("", "no")
            layer_str = w.tags.get("layer", "").strip()
            layer = 0
            if layer_str:
                try:
                    layer = int(round(float(layer_str)))
                except ValueError:
                    layer = 0
            elif is_bridge:
                layer = 1
            elif is_tunnel:
                layer = -1
            layer = max(-7, min(7, layer))
            nname = norm_name(w.tags.get("name", ""))
            ref = w.tags.get("ref", "").strip()
            wid = w.id
            for i in range(len(pts) - 1):
                a = pts[i]; b = pts[i + 1]
                if a[0] == b[0] and a[1] == b[1]:
                    continue
                d, brg = flat_dist_brg(a[0], a[1], b[0], b[1])
                if d < 0.5:
                    continue
                seg = (a[0], a[1], b[0], b[1], a[2], b[2], d, brg, nname, hw, ow, wid, is_bridge, is_tunnel, layer, ref)
                mlat = (a[0] + b[0]) * 0.5
                mlon = (a[1] + b[1]) * 0.5
                grid[(int(mlat / OSM_CELL), int(mlon / OSM_CELL))].append(seg)
                eow_fwd = 1 if ow == 1 else (-1 if ow == -1 else 0)
                eow_rev = -1 if ow == 1 else (1 if ow == -1 else 0)
                adj[a[2]].append((b[2], b[0], b[1], d, brg, nname, hw, eow_fwd, layer, ref))
                rev_brg = (brg + 180.0) % 360.0
                adj[b[2]].append((a[2], a[0], a[1], d, rev_brg, nname, hw, eow_rev, layer, ref))
                self.seg_count += 1

    h = RoadHandlerV4()
    h.apply_file(pbf_path, locations=True)
    print(f"[osm-v4] parsed {pbf_path} in {time.time()-t0:.1f}s: {h.way_count} ways, {h.seg_count} segs, {len(adj)} nodes")
    return grid, adj


def walk_road_v4(adj, start_lat, start_lon, first_nid, first_lat, first_lon,
                 walk_brg, road_name, road_ref, road_hw, road_layer, target_m, walk_against_traffic=True):
    """Walk along OSM road graph up to target_m meters; returns (pts, truncated)."""
    pts = [(start_lat, start_lon)]
    d0, b0 = flat_dist_brg(start_lat, start_lon, first_lat, first_lon)
    if d0 >= target_m:
        frac = target_m / d0
        pts.append((start_lat + frac * (first_lat - start_lat), start_lon + frac * (first_lon - start_lon)))
        return pts, True
    if d0 > 0.5:
        pts.append((first_lat, first_lon))
        cur_brg = b0
    else:
        cur_brg = walk_brg
    traveled = d0
    cur_nid = first_nid
    cur_lat, cur_lon = first_lat, first_lon
    cur_layer = road_layer
    visited = {first_nid}

    for _ in range(90):
        if traveled >= target_m:
            return pts, True
        edges = adj.get(cur_nid)
        if not edges:
            break
        best = None
        best_score = 1e9
        for (nnid, nlat, nlon, elen, ebrg, ename, ehw, eow, elayer, eref) in edges:
            if nnid in visited:
                continue
            if walk_against_traffic and eow == 1:
                continue
            if not walk_against_traffic and eow == -1:
                continue
            if abs(elayer - cur_layer) > 1:
                continue
            turn = adiff(ebrg, cur_brg)
            same_name = bool(road_name and ename == road_name)
            same_ref = bool(road_ref and eref == road_ref)
            max_turn = 55.0 if (same_name or same_ref) else 40.0
            if turn > max_turn:
                continue
            score = turn
            if same_name:
                score -= 25.0
            if same_ref:
                score -= 15.0
            if ehw == road_hw:
                score -= 8.0
            if elayer == cur_layer:
                score -= 5.0
            if score < best_score:
                best_score = score
                best = (nnid, nlat, nlon, elen, ebrg, elayer)
        if best is None:
            break
        nnid, nlat, nlon, elen, ebrg, elayer = best
        if traveled + elen >= target_m:
            rem = target_m - traveled
            frac = rem / max(elen, 1e-6)
            pts.append((cur_lat + frac * (nlat - cur_lat), cur_lon + frac * (nlon - cur_lon)))
            return pts, True
        pts.append((nlat, nlon))
        visited.add(nnid)
        traveled += elen
        cur_nid, cur_lat, cur_lon, cur_brg, cur_layer = nnid, nlat, nlon, ebrg, elayer
    return pts, (traveled >= target_m - 5.0)


def encode_poly_v4(cam_lat, cam_lon, latlon_pts, meta_byte, max_pts=14, eps=5.0):
    """Encode v4 corridor: 1B meta + nPts * (int16 dxM, int16 dyM) cumulative deltas at 1m resolution."""
    if len(latlon_pts) < 2:
        return b"", 0
    cos_lat = math.cos(math.radians(cam_lat))
    xy = [((lo - cam_lon) * 111320.0 * cos_lat, (la - cam_lat) * 111320.0) for (la, lo) in latlon_pts]

    cur_eps = eps
    simp = dp_simplify_xy(xy, cur_eps)
    while len(simp) > max_pts and cur_eps < 25.0:
        cur_eps *= 1.3
        simp = dp_simplify_xy(xy, cur_eps)
    if len(simp) > max_pts:
        idxs = [int(round(i * (len(simp) - 1) / (max_pts - 1))) for i in range(max_pts)]
        simp = [simp[i] for i in idxs]

    if len(simp) < 2:
        return b"", 0
    if len(simp) > 15:
        simp = simp[:15]

    out = bytearray([meta_byte & 0xFF])
    cx, cy = 0, 0
    for (x, y) in simp:
        tx = int(round(x))
        ty = int(round(y))
        ddx = max(-32767, min(32767, tx - cx))
        ddy = max(-32767, min(32767, ty - cy))
        out += struct.pack("<hh", ddx, ddy)
        cx += ddx
        cy += ddy
    return bytes(out), len(simp)



# ===================== v5 ITLPC Arrow Direction Recovery (Offline OSM Gazetteer) =====================

GAZ_SUFS = ("사거리", "삼거리", "네거리", "오거리", "육거리", "교차로", "로터리", "앞", "부근", "입구", "건너편",
            "방향", "방면", "쪽", "진입", "진출", "역", "초교", "초등학교", "중학교", "고등학교", "아파트")

def _gaz_norm(s):
    return re.sub(r"\s+", "", str(s or "").strip(" ()[]:,.-·"))

def _gaz_add(gaz, nm, la, lo, pri):
    nm = _gaz_norm(nm)
    if len(nm) < 2:
        return
    gaz[nm].append((la, lo, pri))
    for suf in ("사거리", "삼거리", "네거리", "오거리", "교차로", "역", "초등학교", "초교", "아파트"):
        if nm.endswith(suf) and len(nm) - len(suf) >= 2:
            gaz[nm[:-len(suf)]].append((la, lo, pri + 1))
            break

def build_offline_gazetteer(pbf_path, records):
    import osmium
    t0 = time.time()
    gaz = collections.defaultdict(list)

    class GazHandler(osmium.SimpleHandler):
        def node(self, n):
            nm = n.tags.get("name")
            if nm and n.location.valid():
                _gaz_add(gaz, nm, n.location.lat, n.location.lon, 0)
        def way(self, w):
            nm = w.tags.get("name")
            if not nm:
                return
            pts = [(nd.location.lat, nd.location.lon) for nd in w.nodes if nd.location.valid()]
            if not pts:
                return
            if w.tags.get("highway"):
                for p in (pts[0], pts[len(pts)//2], pts[-1]):
                    _gaz_add(gaz, nm, p[0], p[1], 2)
            else:
                m = pts[len(pts)//2]
                _gaz_add(gaz, nm, m[0], m[1], 0)

    GazHandler().apply_file(pbf_path, locations=True)
    # Also add each camera's own leading landmark name (never paren/arrow destinations)
    for rec in records:
        it = rec.get("itlpc", "")
        lead = re.split(r"[\(→▶➡]|->", it)[0].strip()
        tok = lead.split()[0] if lead else ""
        if len(tok) >= 3:
            _gaz_add(gaz, tok, rec["lat_e6"] * 1e-6, rec["lon_e6"] * 1e-6, 2)
    print(f"[osm-v5] offline gazetteer built in {time.time()-t0:.1f}s: {len(gaz)} names")
    return gaz

def _gaz_variants(raw_label):
    s = _gaz_norm(raw_label)
    if len(s) < 2:
        return []
    out = [s]
    for suf in GAZ_SUFS:
        if s.endswith(suf) and len(s) - len(suf) >= 2:
            out.append(s[:-len(suf)])
    if not s.endswith("역"):
        out.append(s + "역")
    if s.endswith("초") and len(s) >= 3:
        out.append(s + "등학교")
    return list(dict.fromkeys(out))

def _gaz_locate(gaz, label, cam_lat, cam_lon, max_r=8000.0):
    vs = _gaz_variants(label)
    for vi, v in enumerate(vs):
        pts = gaz.get(v)
        if not pts:
            continue
        near = []
        for (la, lo, pri) in pts:
            if abs(la - cam_lat) > 0.08 or abs(lo - cam_lon) > 0.10:
                continue
            d, _ = flat_dist_brg(cam_lat, cam_lon, la, lo)
            if 80.0 <= d <= max_r:
                near.append((d, pri, la, lo))
        if not near:
            continue
        near.sort(key=lambda x: x[0])
        clusters = []
        for item in near:
            for cl in clusters:
                d_cl, _ = flat_dist_brg(cl[0][2], cl[0][3], item[2], item[3])
                if d_cl < 500.0:
                    cl.append(item)
                    break
            else:
                clusters.append([item])
        if len(clusters) == 1 or (clusters[0][0][0] * 2.5 <= clusters[1][0][0]):
            cl = clusters[0]
            la_m = sum(x[2] for x in cl) / len(cl)
            lo_m = sum(x[3] for x in cl) / len(cl)
            d_m, _ = flat_dist_brg(cam_lat, cam_lon, la_m, lo_m)
            return (la_m, lo_m, d_m, vi == 0)
    return None

def resolve_itlpc_ultra_ab(gaz, itlpc, cam_lat, cam_lon, road_axis_deg):
    """High-precision Method (a): resolve (A->B) in ITLPC with camera-between-A-and-B geometric check."""
    if not itlpc:
        return None
    s = itlpc.replace("-->", "→").replace("->", "→").replace("▶", "→").replace("➡", "→").replace("⇒", "→")
    if "→" not in s or "↔" in s or "양방향" in s or "전방향" in s:
        return None
    left, right = s.split("→", 1)
    a_txt = re.split(r"[(:,[\/]", left)[-1].strip(" ()[]")
    b_txt = re.split(r"[)\],(\[\/]", right.strip())[0].strip(" ()[]")
    a_txt = re.sub(r"(에서|방면|방향)$", "", a_txt).strip()
    b_txt = re.sub(r"(방향|방면|쪽|진입|진출)$", "", b_txt).strip()
    if len(a_txt) < 2 or len(b_txt) < 2:
        return None
    A = _gaz_locate(gaz, a_txt, cam_lat, cam_lon)
    B = _gaz_locate(gaz, b_txt, cam_lat, cam_lon)
    if not A or not B:
        return None
    dab, vbrg = flat_dist_brg(A[0], A[1], B[0], B[1])
    if dab < 300.0:
        return None
    ax = road_axis_deg % 180.0
    if min(adiff(vbrg, ax), adiff(vbrg, (ax + 180.0) % 360.0)) > 30.0:
        return None
    da, brg_ac = flat_dist_brg(A[0], A[1], cam_lat, cam_lon)
    db, brg_cb = flat_dist_brg(cam_lat, cam_lon, B[0], B[1])
    ok_a = (da < 250.0) or (adiff(brg_ac, vbrg) <= 45.0)
    ok_b = (db < 250.0) or (adiff(brg_cb, vbrg) <= 45.0)
    if not (ok_a and ok_b):
        return None
    return ax if adiff(vbrg, ax) <= adiff(vbrg, (ax + 180.0) % 360.0) else (ax + 180.0) % 360.0

def enrich_records_v4(records, grid, adj, gaz=None, label='v4'):
    """Compute v4 travelBearing, dirConf, and 1m-resolution approach corridors with layer/bridge/tunnel."""
    t0 = time.time()
    stats = collections.Counter()
    candidates_poly = []

    for idx, rec in enumerate(records):
        rec["v4_travel_brg_u8"] = 0
        rec["v4_dir_conf"] = CAM_DIR_NONE
        rec["v4_poly_bytes"] = b""
        rec["v4_poly_pts"] = 0
        rec["v4_poly_bidir"] = False

        lat, lon = rec["lat"], rec["lon"]
        ci, cj = int(lat / OSM_CELL), int(lon / OSM_CELL)
        cands = []
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                for s in grid.get((ci + di, cj + dj), ()):
                    g = seg_geo(lat, lon, s)
                    if g is not None and g[0] <= 55.0:
                        cands.append((g, s))
        if not cands:
            stats["no_osm_road"] += 1
            continue

        rn = norm_name(rec["road_nm"])
        non_svc_cands = [c for c in cands if c[1][9] != "service"]
        named = [c for c in non_svc_cands if rn and c[1][8] == rn]
        if named:
            pool = named
        else:
            pool = [c for c in non_svc_cands if c[0][0] <= 25.0]
            if not pool:
                pool = [c for c in cands if c[0][0] <= 20.0]
        if not pool:
            stats["no_osm_road"] += 1
            continue

        (d, cross, t, qlat, qlon), s = min(pool, key=lambda c: c[0][0])
        wb = s[7]
        ow = s[10]
        hw = s[9]
        sname = s[8]
        is_bridge, is_tunnel, layer, sref = s[12], s[13], s[14], s[15]

        travel_brg = None
        dir_conf = CAM_DIR_NONE
        is_section = rec["ctype"] in (CAM_TYPE_SECTION_START, CAM_TYPE_SECTION_END)

        if rec["dir_flag"] == 3 or (gaz is not None and rec.get("v5_merged_opp")):
            stats["dir3_unknown"] += 1
        else:
            if gaz is not None:
                ab_brg = resolve_itlpc_ultra_ab(gaz, rec.get("itlpc", ""), lat, lon, wb)
                if ab_brg is not None:
                    travel_brg = ab_brg
                    dir_conf = CAM_DIR_HIGH
                    stats["high_itlpc_ab"] += 1
            if dir_conf == CAM_DIR_NONE and ow != 0 and d <= 20.0:
                ow_brg = wb if ow == 1 else (wb + 180.0) % 360.0
                opp = any(
                    c[1][10] != 0
                    and adiff((c[1][7] if c[1][10] == 1 else (c[1][7] + 180.0) % 360.0), ow_brg) > 130.0
                    and c[0][0] <= 25.0
                    for c in cands
                )
                if not opp:
                    travel_brg = ow_brg
                    dir_conf = CAM_DIR_HIGH
                    stats["high_oneway"] += 1

            if dir_conf == CAM_DIR_NONE and not is_section:
                weak = (rec["sido"] in WEAK_SIDO) or (rec["road_knd"] == "군도")
                side_brg = wb if cross < 0.0 else (wb + 180.0) % 360.0
                if not weak and 6.5 <= d <= 35.0:
                    travel_brg = side_brg
                    dir_conf = CAM_DIR_HIGH
                    stats["high_offset"] += 1
                elif not weak and 3.0 <= d < 6.5:
                    travel_brg = side_brg
                    dir_conf = CAM_DIR_LOW
                    stats["low_offset"] += 1
                else:
                    stats["unknown_offset_or_weak"] += 1

        if travel_brg is not None and dir_conf != CAM_DIR_NONE:
            rec["v4_travel_brg_u8"] = int(round((travel_brg % 360.0) * 256.0 / 360.0)) & 0xFF
            rec["v4_dir_conf"] = dir_conf

        base_meta = ((layer + 8) & 0x0F)
        if is_bridge: base_meta |= CORRIDOR_META_BRIDGE
        if is_tunnel: base_meta |= CORRIDOR_META_TUNNEL
        if ow != 0:   base_meta |= CORRIDOR_META_ONEWAY

        if travel_brg is not None and dir_conf == CAM_DIR_HIGH:
            back_brg = (travel_brg + 180.0) % 360.0
            if adiff(back_brg, wb) < 90.0:
                first_nid, first_lat, first_lon = s[5], s[2], s[3]
            else:
                first_nid, first_lat, first_lon = s[4], s[0], s[1]
            pts, trunc = walk_road_v4(adj, qlat, qlon, first_nid, first_lat, first_lon,
                                      back_brg, sname or rn, sref, hw, layer,
                                      target_m=550.0, walk_against_traffic=True)
            meta = base_meta | (CORRIDOR_META_TRUNCATED if trunc else 0)
            pbytes, npts = encode_poly_v4(lat, lon, pts, meta, max_pts=14, eps=5.0)
            if npts >= 2:
                prio = (0, HW_PRIORITY.get(hw, 8), idx)
                candidates_poly.append((prio, idx, pbytes, npts, False))
        elif d <= 35.0:
            pts_a, tr_a = walk_road_v4(adj, qlat, qlon, s[4], s[0], s[1],
                                       (wb + 180.0) % 360.0, sname or rn, sref, hw, layer,
                                       target_m=450.0, walk_against_traffic=True)
            pts_b, tr_b = walk_road_v4(adj, qlat, qlon, s[5], s[2], s[3],
                                       wb, sname or rn, sref, hw, layer,
                                       target_m=450.0, walk_against_traffic=False)
            combined = list(reversed(pts_a[1:])) + [(qlat, qlon)] + pts_b[1:]
            meta = base_meta | (CORRIDOR_META_TRUNCATED if (tr_a or tr_b) else 0)
            pbytes, npts = encode_poly_v4(lat, lon, combined, meta, max_pts=14, eps=5.0)
            if npts >= 2:
                prio = (1 if dir_conf == CAM_DIR_LOW else 2, HW_PRIORITY.get(hw, 8), idx)
                candidates_poly.append((prio, idx, pbytes, npts, True))

    num_recs = len(records)
    num_blocks = (num_recs + 255) // 256
    base_v4_size = 48 + (GRID_ROWS * GRID_COLS + 1) * 4 + num_recs * 16 + num_blocks * 4 + num_recs * 2
    poly_budget = MAX_V4_BYTES - base_v4_size
    candidates_poly.sort(key=lambda x: x[0])

    used_poly_bytes = 0
    poly_kept = collections.Counter()
    for (prio, idx, pbytes, npts, is_bidir) in candidates_poly:
        if used_poly_bytes + len(pbytes) > poly_budget:
            poly_kept["dropped_budget"] += 1
            continue
        records[idx]["v4_poly_bytes"] = pbytes
        records[idx]["v4_poly_pts"] = npts
        records[idx]["v4_poly_bidir"] = is_bidir
        used_poly_bytes += len(pbytes)
        tier = "high" if prio[0] == 0 else ("low" if prio[0] == 1 else "bidir")
        poly_kept[tier] += 1

    print(f"[{label}] enriched {num_recs} cams in {time.time()-t0:.1f}s")
    print(f"[{label}] dir stats: {dict(stats)}")
    print(f"[{label}] poly stats: {dict(poly_kept)} | used={used_poly_bytes}/{poly_budget} B")
    return stats, poly_kept

def build_db(raw_path, out_dir, write_header=True, manifest_path=None, dataset_date=None, osm_pbf=None):
    global DATASET_DATE
    if dataset_date:
        DATASET_DATE = dataset_date
    with open(raw_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    rows = data["rows"]

    stats = {
        "total_raw": len(rows),
        "dropped_non_speed": 0,
        "dropped_bad_coord": 0,
        "dropped_dup": 0,
        "kept": 0,
    }
    type_counts = {}
    ref_dates = []
    seen = {}
    cells = [[] for _ in range(GRID_ROWS * GRID_COLS)]

    for r in rows:
        cls = classify_record(r)
        if cls is None:
            stats["dropped_non_speed"] += 1
            continue
        lat = parse_float(r.get("LATITUDE"))
        lon = parse_float(r.get("LONGITUDE"))
        if lat is None or lon is None or not (33.0 <= lat < 38.99 and 124.5 <= lon < 132.49):
            stats["dropped_bad_coord"] += 1
            continue

        spd, ctype, dir_flag, flags, sctn_len_m, road_nm, road_no, itlpc, sido, road_knd = cls
        scale = 2500 if ctype in (CAM_TYPE_SECTION_START, CAM_TYPE_SECTION_END) else 6500
        dk = (int(round(lat * scale)), int(round(lon * scale)), spd, ctype)
        if dk in seen:
            prev = seen[dk]
            # If a dropped duplicate at the same spot has the opposite direction code (1 vs 2)
            # or a different arrow ITLPC, mark as merged bidirectional twin so v5 never makes it 1-way!
            if (prev["dir_flag"] in (1, 2) and dir_flag in (1, 2) and prev["dir_flag"] != dir_flag) or (
                "→" in itlpc.replace("->", "→") and "→" in prev["itlpc"].replace("->", "→") and itlpc != prev["itlpc"]
            ):
                prev["v5_merged_opp"] = True
            stats["dropped_dup"] += 1
            continue

        lat_e6 = int(round(lat * 1_000_000))
        lon_e6 = int(round(lon * 1_000_000))
        gr = max(0, min(GRID_ROWS - 1, int((lat - GRID_LAT_MIN) / GRID_LAT_STEP)))
        gc = max(0, min(GRID_COLS - 1, int((lon - GRID_LON_MIN) / GRID_LON_STEP)))
        cell_idx = gr * GRID_COLS + gc
        rec_obj = {
            "lat": lat, "lon": lon,
            "lat_e6": lat_e6, "lon_e6": lon_e6,
            "spd": spd, "ctype": ctype, "dir_flag": dir_flag, "flags": flags,
            "sctn_len_m": sctn_len_m, "road_nm": road_nm, "road_no": road_no,
            "itlpc": itlpc, "sido": sido, "road_knd": road_knd,
            "partner_idx": 0xFFFF,
            "v5_merged_opp": False,
        }
        seen[dk] = rec_obj
        cells[cell_idx].append(rec_obj)

        stats["kept"] += 1
        type_counts[ctype] = type_counts.get(ctype, 0) + 1
        rd = str(r.get("REFERENCE_DATE", "")).strip()
        if rd:
            ref_dates.append(rd)

    grid_offsets = []
    records = []
    for c_recs in cells:
        grid_offsets.append(len(records))
        c_recs.sort(key=lambda x: (x["lat_e6"], x["lon_e6"]))
        records.extend(c_recs)
    grid_offsets.append(len(records))
    assert len(records) == stats["kept"]

    # Pair section START (type=3) with section END (type=4)
    starts = [i for i, rec in enumerate(records) if rec["ctype"] == CAM_TYPE_SECTION_START]
    ends   = [i for i, rec in enumerate(records) if rec["ctype"] == CAM_TYPE_SECTION_END]
    paired_count = 0
    used_ends = set()

    for si in starts:
        s = records[si]
        best_ei = None
        best_score = 1e18
        best_dist = 0.0
        for ei in ends:
            if ei in used_ends:
                continue
            e = records[ei]
            if e["spd"] != s["spd"]:
                continue
            if s["dir_flag"] in (1, 2) and e["dir_flag"] in (1, 2) and s["dir_flag"] != e["dir_flag"]:
                continue
            if abs(s["lat"] - e["lat"]) > 0.35 or abs(s["lon"] - e["lon"]) > 0.45:
                continue
            dist_m = haversine_m(s["lat"], s["lon"], e["lat"], e["lon"])
            if dist_m < 250.0 or dist_m > 35000.0:
                continue
            same_road = False
            if s["road_nm"] and e["road_nm"] and (s["road_nm"] == e["road_nm"] or s["road_nm"] in e["road_nm"] or e["road_nm"] in s["road_nm"]):
                same_road = True
            elif s["road_no"] and e["road_no"] and s["road_no"] == e["road_no"]:
                same_road = True
            exp_len = s["sctn_len_m"] or e["sctn_len_m"]
            if exp_len > 0:
                if dist_m < exp_len * 0.40 or dist_m > exp_len * 1.25:
                    continue
                len_err = abs(dist_m - exp_len * 0.90) / max(exp_len, 500.0)
                both_len_bonus = 0.0
                if s["sctn_len_m"] > 0 and e["sctn_len_m"] > 0:
                    if abs(s["sctn_len_m"] - e["sctn_len_m"]) <= max(200, exp_len * 0.08):
                        both_len_bonus = -0.5
                    else:
                        continue
                score = len_err + (0.0 if same_road else 1.5) + both_len_bonus
            else:
                if not same_road or dist_m > 18000.0:
                    continue
                score = dist_m / 10000.0
            if score < best_score:
                best_score = score
                best_ei = ei
                best_dist = dist_m

        if best_ei is not None:
            e = records[best_ei]
            used_ends.add(best_ei)
            final_len = s["sctn_len_m"] or e["sctn_len_m"] or int(round(best_dist))
            s["partner_idx"] = best_ei
            s["sctn_len_m"] = min(65535, final_len)
            e["partner_idx"] = si
            e["sctn_len_m"] = min(65535, final_len)
            paired_count += 1

    # ---- Write v2 DB (cameras_db.bin) ----
    packed_v2 = bytearray()
    for rec in records:
        packed_v2 += struct.pack(
            "<iiBBBBHH",
            rec["lat_e6"], rec["lon_e6"],
            rec["spd"], rec["ctype"], rec["dir_flag"], rec["flags"],
            rec["partner_idx"], rec["sctn_len_m"],
        )

    grid_bytes = struct.pack(f"<{len(grid_offsets)}I", *grid_offsets)
    payload_v2 = grid_bytes + bytes(packed_v2)
    crc_v2 = zlib.crc32(payload_v2) & 0xFFFFFFFF

    header_v2 = struct.pack(
        "<4sHHIIHHIII",
        b"TCAM", 2, 32, DATASET_DATE, stats["kept"],
        GRID_ROWS, GRID_COLS, 32, 32 + len(grid_bytes), crc_v2,
    )
    blob_v2 = header_v2 + payload_v2
    bin_v2_path = os.path.join(out_dir, "cameras_db.bin")
    with open(bin_v2_path, "wb") as f:
        f.write(blob_v2)
    print(f"[build-v2] blob={len(blob_v2)} B ({len(blob_v2)/1024:.1f} KB), count={stats['kept']}, crc=0x{crc_v2:08X}")

    # ---- Write v3 DB (cameras_db_v3.bin) if OSM PBF provided ----
    blob_v3 = None
    crc_v3 = None
    if osm_pbf and os.path.exists(osm_pbf):
        grid_osm, adj_osm = load_osm_road_graph(osm_pbf)
        enrich_records_v3(records, grid_osm, adj_osm)

        packed_v3 = bytearray()
        num_recs = len(records)
        num_blocks = (num_recs + 255) // 256
        block_base = [0] * num_blocks
        rel_off = [0xFFFF] * num_recs
        poly_data = bytearray()

        for b in range(num_blocks):
            block_base[b] = len(poly_data)
            start_i = b * 256
            end_i = min(num_recs, start_i + 256)
            for idx in range(start_i, end_i):
                rec = records[idx]
                pbytes = rec["poly_bytes"]
                npts = rec["poly_pts"]
                if npts > 0 and pbytes:
                    ro = len(poly_data) - block_base[b]
                    assert ro < 0xFFFF, f"Block {b} poly overflow: {ro}"
                    rel_off[idx] = ro
                    poly_data += pbytes
                v3_flags = (
                    (rec["flags"] & CAM_FLAG_SCHOOL_ZONE)
                    | ((rec["dir_conf"] & 0x03) << 1)
                    | (CAM_FLAG_POLY_BIDIR if rec["poly_bidir"] else 0)
                    | ((npts & 0x0F) << 4)
                )
                packed_v3 += struct.pack(
                    "<iiBBBBHH",
                    rec["lat_e6"], rec["lon_e6"],
                    rec["spd"], rec["ctype"], rec["travel_brg_u8"], v3_flags,
                    rec["partner_idx"], rec["sctn_len_m"],
                )

        poly_index_bytes = struct.pack(f"<{num_blocks}I", *block_base) + struct.pack(f"<{num_recs}H", *rel_off)
        header_size_v3 = 48
        grid_off_v3 = header_size_v3
        recs_off_v3 = grid_off_v3 + len(grid_bytes)
        poly_idx_off_v3 = recs_off_v3 + len(packed_v3)
        poly_dat_off_v3 = poly_idx_off_v3 + len(poly_index_bytes)
        payload_v3 = grid_bytes + bytes(packed_v3) + poly_index_bytes + bytes(poly_data)
        total_v3 = header_size_v3 + len(payload_v3)
        assert total_v3 <= SLOT_SIZE_BYTES, f"v3 DB too large: {total_v3} > {SLOT_SIZE_BYTES}"
        crc_v3 = zlib.crc32(payload_v3) & 0xFFFFFFFF

        header_v3 = struct.pack(
            "<4sHHIIHHIIIIIII",
            b"TCAM", 3, header_size_v3, DATASET_DATE, stats["kept"],
            GRID_ROWS, GRID_COLS, grid_off_v3, recs_off_v3, crc_v3,
            poly_idx_off_v3, poly_dat_off_v3, total_v3, 0,
        )
        assert len(header_v3) == 48
        blob_v3 = header_v3 + payload_v3
        bin_v3_path = os.path.join(out_dir, "cameras_db_v3.bin")
        with open(bin_v3_path, "wb") as f:
            f.write(blob_v3)
        print(f"[build-v3] blob={len(blob_v3)} B ({len(blob_v3)/1024:.1f} KB / {SLOT_SIZE_BYTES/1024:.0f} KB), "
              f"polyIdx={len(poly_index_bytes)}B, polyData={len(poly_data)}B, crc=0x{crc_v3:08X}")


    if 'grid_osm' in locals():
        del grid_osm, adj_osm
        import gc; gc.collect()

    # ---- Write v4 DB (cameras_db_v4.bin) if OSM PBF provided ----
    blob_v4 = None
    crc_v4 = None
    if osm_pbf and os.path.exists(osm_pbf):
        grid_v4, adj_v4 = load_osm_road_graph_v4(osm_pbf)
        enrich_records_v4(records, grid_v4, adj_v4)

        packed_v4 = bytearray()
        num_recs = len(records)
        num_blocks = (num_recs + 255) // 256
        block_base_v4 = [0] * num_blocks
        rel_off_v4 = [0xFFFF] * num_recs
        poly_data_v4 = bytearray()

        for b in range(num_blocks):
            block_base_v4[b] = len(poly_data_v4)
            start_i = b * 256
            end_i = min(num_recs, start_i + 256)
            for idx in range(start_i, end_i):
                rec = records[idx]
                pbytes = rec["v4_poly_bytes"]
                npts = rec["v4_poly_pts"]
                if npts > 0 and pbytes:
                    ro = len(poly_data_v4) - block_base_v4[b]
                    assert ro < 0xFFFF, f"Block {b} v4 poly overflow: {ro}"
                    rel_off_v4[idx] = ro
                    poly_data_v4 += pbytes
                v4_flags = (
                    (rec["flags"] & CAM_FLAG_SCHOOL_ZONE)
                    | ((rec["v4_dir_conf"] & 0x03) << 1)
                    | (CAM_FLAG_POLY_BIDIR if rec["v4_poly_bidir"] else 0)
                    | ((npts & 0x0F) << 4)
                )
                packed_v4 += struct.pack(
                    "<iiBBBBHH",
                    rec["lat_e6"], rec["lon_e6"],
                    rec["spd"], rec["ctype"], rec["v4_travel_brg_u8"], v4_flags,
                    rec["partner_idx"], rec["sctn_len_m"],
                )

        poly_index_v4 = struct.pack(f"<{num_blocks}I", *block_base_v4) + struct.pack(f"<{num_recs}H", *rel_off_v4)
        header_size_v4 = 48
        grid_off_v4 = header_size_v4
        recs_off_v4 = grid_off_v4 + len(grid_bytes)
        poly_idx_off_v4 = recs_off_v4 + len(packed_v4)
        poly_dat_off_v4 = poly_idx_off_v4 + len(poly_index_v4)
        payload_v4 = grid_bytes + bytes(packed_v4) + poly_index_v4 + bytes(poly_data_v4)
        total_v4 = header_size_v4 + len(payload_v4)
        assert total_v4 <= PARTITION_SIZE_BYTES, f"v4 DB too large: {total_v4} > {PARTITION_SIZE_BYTES}"
        crc_v4 = zlib.crc32(payload_v4) & 0xFFFFFFFF

        header_v4 = struct.pack(
            "<4sHHIIHHIIIIIII",
            b"TCAM", 4, header_size_v4, DATASET_DATE, stats["kept"],
            GRID_ROWS, GRID_COLS, grid_off_v4, recs_off_v4, crc_v4,
            poly_idx_off_v4, poly_dat_off_v4, total_v4, 1,
        )
        assert len(header_v4) == 48
        blob_v4 = header_v4 + payload_v4
        bin_v4_path = os.path.join(out_dir, "cameras_db_v4.bin")
        with open(bin_v4_path, "wb") as f:
            f.write(blob_v4)
        print(f"[build-v4] blob={len(blob_v4)} B ({len(blob_v4)/1024:.1f} KB / {PARTITION_SIZE_BYTES/1024:.0f} KB), "
              f"polyIdx={len(poly_index_v4)}B, polyData={len(poly_data_v4)}B, crc=0x{crc_v4:08X}")

        # ---- Write v5 DB (cameras_db_v5.bin): v4 + ITLPC ultra_AB direction recovery ----
        gaz_v5 = build_offline_gazetteer(osm_pbf, records)
        enrich_records_v4(records, grid_v4, adj_v4, gaz=gaz_v5, label="v5")

        packed_v5 = bytearray()
        block_base_v5 = [0] * num_blocks
        rel_off_v5 = [0xFFFF] * num_recs
        poly_data_v5 = bytearray()

        for b in range(num_blocks):
            block_base_v5[b] = len(poly_data_v5)
            start_i = b * 256
            end_i = min(num_recs, start_i + 256)
            for idx in range(start_i, end_i):
                rec = records[idx]
                pbytes = rec["v4_poly_bytes"]
                npts = rec["v4_poly_pts"]
                if npts > 0 and pbytes:
                    ro = len(poly_data_v5) - block_base_v5[b]
                    assert ro < 0xFFFF, f"Block {b} v5 poly overflow: {ro}"
                    rel_off_v5[idx] = ro
                    poly_data_v5 += pbytes
                v5_flags = (
                    (rec["flags"] & CAM_FLAG_SCHOOL_ZONE)
                    | ((rec["v4_dir_conf"] & 0x03) << 1)
                    | (CAM_FLAG_POLY_BIDIR if rec["v4_poly_bidir"] else 0)
                    | ((npts & 0x0F) << 4)
                )
                packed_v5 += struct.pack(
                    "<iiBBBBHH",
                    rec["lat_e6"], rec["lon_e6"],
                    rec["spd"], rec["ctype"], rec["v4_travel_brg_u8"], v5_flags,
                    rec["partner_idx"], rec["sctn_len_m"],
                )

        poly_index_v5 = struct.pack(f"<{num_blocks}I", *block_base_v5) + struct.pack(f"<{num_recs}H", *rel_off_v5)
        header_size_v5 = 48
        grid_off_v5 = header_size_v5
        recs_off_v5 = grid_off_v5 + len(grid_bytes)
        poly_idx_off_v5 = recs_off_v5 + len(packed_v5)
        poly_dat_off_v5 = poly_idx_off_v5 + len(poly_index_v5)
        payload_v5 = grid_bytes + bytes(packed_v5) + poly_index_v5 + bytes(poly_data_v5)
        total_v5 = header_size_v5 + len(payload_v5)
        assert total_v5 <= PARTITION_SIZE_BYTES, f"v5 DB too large: {total_v5} > {PARTITION_SIZE_BYTES}"
        crc_v5 = zlib.crc32(payload_v5) & 0xFFFFFFFF

        header_v5 = struct.pack(
            "<4sHHIIHHIIIIIII",
            b"TCAM", 5, header_size_v5, DATASET_DATE, stats["kept"],
            GRID_ROWS, GRID_COLS, grid_off_v5, recs_off_v5, crc_v5,
            poly_idx_off_v5, poly_dat_off_v5, total_v5, 1,
        )
        assert len(header_v5) == 48
        blob_v5 = header_v5 + payload_v5
        bin_v5_path = os.path.join(out_dir, "cameras_db_v5.bin")
        with open(bin_v5_path, "wb") as f:
            f.write(blob_v5)
        print(f"[build-v5] blob={len(blob_v5)} B ({len(blob_v5)/1024:.1f} KB / {PARTITION_SIZE_BYTES/1024:.0f} KB), "
              f"polyIdx={len(poly_index_v5)}B, polyData={len(poly_data_v5)}B, crc=0x{crc_v5:08X}")

    if manifest_path and os.path.exists(manifest_path):
        with open(manifest_path, "r", encoding="utf-8") as mf:
            mdata = json.load(mf)
        changed = False
        new_crc_v2 = f"0x{crc_v2:08X}"
        if new_crc_v2 != mdata.get("camdb_crc", "") or int(mdata.get("camdb_date", 0)) < DATASET_DATE:
            mdata["camdb_date"] = DATASET_DATE
            mdata["camdb_count"] = stats["kept"]
            mdata["camdb_size"] = len(blob_v2)
            mdata["camdb_crc"] = new_crc_v2
            changed = True
        if blob_v3 is not None:
            new_crc_v3 = f"0x{crc_v3:08X}"
            if (new_crc_v3 != mdata.get("camdb_v3_crc", "")
                    or int(mdata.get("camdb_v3_date", 0)) < DATASET_DATE
                    or "camdb_v3_url" not in mdata):
                mdata["camdb_v3_date"] = DATASET_DATE
                mdata["camdb_v3_count"] = stats["kept"]
                mdata["camdb_v3_size"] = len(blob_v3)
                mdata["camdb_v3_crc"] = new_crc_v3
                mdata["camdb_v3_url"] = "https://raw.githubusercontent.com/BlackHun1986/tesla-display-updates/main/cameras_db_v3.bin"
                changed = True
        if blob_v4 is not None:
            new_crc_v4 = f"0x{crc_v4:08X}"
            if (new_crc_v4 != mdata.get("camdb_v4_crc", "")
                    or int(mdata.get("camdb_v4_date", 0)) < DATASET_DATE
                    or "camdb_v4_url" not in mdata):
                mdata["camdb_v4_date"] = DATASET_DATE
                mdata["camdb_v4_count"] = stats["kept"]
                mdata["camdb_v4_size"] = len(blob_v4)
                mdata["camdb_v4_crc"] = new_crc_v4
                mdata["camdb_v4_url"] = "https://raw.githubusercontent.com/BlackHun1986/tesla-display-updates/main/cameras_db_v4.bin"
                changed = True
        if blob_v5 is not None:
            new_crc_v5 = f"0x{crc_v5:08X}"
            if (new_crc_v5 != mdata.get("camdb_v5_crc", "")
                    or int(mdata.get("camdb_v5_date", 0)) < DATASET_DATE
                    or "camdb_v5_url" not in mdata):
                mdata["camdb_v5_date"] = DATASET_DATE
                mdata["camdb_v5_count"] = stats["kept"]
                mdata["camdb_v5_size"] = len(blob_v5)
                mdata["camdb_v5_crc"] = new_crc_v5
                mdata["camdb_v5_url"] = "https://raw.githubusercontent.com/BlackHun1986/tesla-display-updates/main/cameras_db_v5.bin"
                changed = True
        if changed:
            with open(manifest_path, "w", encoding="utf-8") as mf:
                json.dump(mdata, mf, indent=2)
                mf.write("\n")
            print(f"[manifest] updated {manifest_path}")
        else:
            print(f"[manifest] unchanged")

    if not write_header:
        return

    h_path = os.path.join(out_dir, "cameras_db.h")
    with open(h_path, "w", encoding="utf-8") as f:
        f.write("// Auto-generated by fetch_and_build_cameras.py — DO NOT EDIT\n")
        f.write("#pragma once\n#include <stdint.h>\n#include <stddef.h>\n#include <pgmspace.h>\n\n")
        f.write(f"static constexpr size_t CAMERAS_DB_BLOB_LEN = {len(blob_v2)};\n")
        f.write("alignas(4) static const uint8_t CAMERAS_DB_BLOB[] PROGMEM = {\n")
        for i in range(0, len(blob_v2), 16):
            chunk = blob_v2[i:i+16]
            f.write("  " + ",".join(f"0x{b:02X}" for b in chunk) + ",\n")
        f.write("};\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--fetch", action="store_true", help="Re-download raw JSON from data.go.kr")
    ap.add_argument("--raw", default="raw_cameras.json")
    ap.add_argument("--osm-pbf", default=None, help="Path to south-korea-latest.osm.pbf for v3 DB")
    ap.add_argument("--out-dir", default=".")
    ap.add_argument("--no-header", action="store_true", help="Skip generating cameras_db.h")
    ap.add_argument("--update-manifest", default=None, help="Path to manifest.json to update")
    args = ap.parse_args()
    detected_date = None
    if args.fetch or not os.path.exists(args.raw):
        detected_date = detect_dataset_date(int(datetime.date.today().strftime("%Y%m%d")))
        download_raw(args.raw)
    build_db(args.raw, args.out_dir, write_header=not args.no_header,
             manifest_path=args.update_manifest, dataset_date=detected_date, osm_pbf=args.osm_pbf)

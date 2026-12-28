#!/usr/bin/env python3
"""
Download & compile Korean National Speed Camera DB (전국무인교통단속카메라표준데이터)
from 공공데이터포털 (https://www.data.go.kr/data/15028200/standard.do)
into a self-contained, versioned binary blob (cameras_db.bin) and PROGMEM header (cameras_db.h).

Binary format v2:
  Header (32 bytes, little-endian):
    magic[4]        = "TCAM"
    formatVersion   = 2 (uint16)
    headerSize      = 32 (uint16)
    datasetDate     = YYYYMMDD (uint32)
    recordCount     = N (uint32)
    gridRows        = 60 (uint16)
    gridCols        = 80 (uint16)
    gridOffset      = 32 (uint32)
    recordsOffset   = 32 + (gridRows*gridCols + 1)*4 (uint32)
    crc32           = IEEE CRC32 of [gridOffset .. end] (uint32)
  Grid index: (gridRows * gridCols + 1) uint32 offsets into records[]
  Records (16 bytes each, packed):
    int32  latE6
    int32  lonE6
    uint8  limitKmh
    uint8  type         (1=과속, 2=신호/과속, 3=구간시점, 4=구간종점, 5=다기능)
    uint8  dirFlag      (0=unknown, 1=상행, 2=하행, 3=양방향)
    uint8  flags        (bit0=어린이보호구역)
    uint16 partnerIdx   (0xFFFF if none; paired section end/start index in records[])
    uint16 sectionLenM  (section length in meters, 0 if N/A)

Usage:
  python3 fetch_and_build_cameras.py [--fetch] [--raw PATH] [--out-dir DIR]
"""
import argparse
import json
import math
import os
import struct
import urllib.parse
import urllib.request
import re
import datetime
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
    os.makedirs(os.path.dirname(raw_path), exist_ok=True)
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
    a = math.sin(dp/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2 * r * math.asin(min(1.0, math.sqrt(a)))

def parse_section_len_m(v):
    x = parse_float(v)
    if x is None or x <= 0:
        return 0
    # In data.go.kr standard data, OVRSPD_REGLT_SCTN_LT is in meters (e.g. 5200) or km (e.g. 7.97)
    if x < 100.0:
        m = int(round(x * 1000.0))
    else:
        m = int(round(x))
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
    flags = 1 if prtc == "2" else 0
    sctn_len_m = parse_section_len_m(r.get("OVRSPD_REGLT_SCTN_LT")) if ctype in (CAM_TYPE_SECTION_START, CAM_TYPE_SECTION_END) else 0
    road_nm = str(r.get("ROAD_ROUTE_NM", "")).strip()
    road_no = str(r.get("ROAD_ROUTE_NO", "")).strip()
    itlpc = str(r.get("ITLPC", "")).strip()
    return (spd, ctype, dir_flag, flags, sctn_len_m, road_nm, road_no, itlpc)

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

def build_db(raw_path, out_dir, write_header=True, manifest_path=None, dataset_date=None):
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
    seen = set()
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

        spd, ctype, dir_flag, flags, sctn_len_m, road_nm, road_no, itlpc = cls
        # Dedup key (~15m for normal, ~40m for multi-lane section gantries)
        scale = 2500 if ctype in (CAM_TYPE_SECTION_START, CAM_TYPE_SECTION_END) else 6500
        dk = (int(round(lat * scale)), int(round(lon * scale)), spd, ctype)
        if dk in seen:
            stats["dropped_dup"] += 1
            continue
        seen.add(dk)

        lat_e6 = int(round(lat * 1_000_000))
        lon_e6 = int(round(lon * 1_000_000))
        gr = max(0, min(GRID_ROWS - 1, int((lat - GRID_LAT_MIN) / GRID_LAT_STEP)))
        gc = max(0, min(GRID_COLS - 1, int((lon - GRID_LON_MIN) / GRID_LON_STEP)))
        cell_idx = gr * GRID_COLS + gc
        cells[cell_idx].append({
            "lat": lat, "lon": lon,
            "lat_e6": lat_e6, "lon_e6": lon_e6,
            "spd": spd, "ctype": ctype, "dir_flag": dir_flag, "flags": flags,
            "sctn_len_m": sctn_len_m, "road_nm": road_nm, "road_no": road_no,
            "itlpc": itlpc, "partner_idx": 0xFFFF,
        })

        stats["kept"] += 1
        type_counts[ctype] = type_counts.get(ctype, 0) + 1
        rd = str(r.get("REFERENCE_DATE", "")).strip()
        if rd:
            ref_dates.append(rd)

    # Flatten into final sorted record list so indices are finalized before section pairing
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
    sample_pairs = []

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
            # Direction check when both specify 1 or 2
            if s["dir_flag"] in (1, 2) and e["dir_flag"] in (1, 2) and s["dir_flag"] != e["dir_flag"]:
                continue
            # Quick lat/lon pre-filter (~0.35 deg ≈ 38 km)
            if abs(s["lat"] - e["lat"]) > 0.35 or abs(s["lon"] - e["lon"]) > 0.45:
                continue
            dist_m = haversine_m(s["lat"], s["lon"], e["lat"], e["lon"])
            if dist_m < 250.0 or dist_m > 35000.0:
                continue

            # Road route affinity
            same_road = False
            if s["road_nm"] and e["road_nm"] and (s["road_nm"] == e["road_nm"] or s["road_nm"] in e["road_nm"] or e["road_nm"] in s["road_nm"]):
                same_road = True
            elif s["road_no"] and e["road_no"] and s["road_no"] == e["road_no"]:
                same_road = True

            exp_len = s["sctn_len_m"] or e["sctn_len_m"]
            if exp_len > 0:
                # Straight-line distance should be 0.45x .. 1.25x of road section length
                if dist_m < exp_len * 0.40 or dist_m > exp_len * 1.25:
                    continue
                len_err = abs(dist_m - exp_len * 0.90) / max(exp_len, 500.0)
                # Bonus if both report nearly identical section length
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
            if len(sample_pairs) < 5:
                sample_pairs.append((si, best_ei, s["lat"], s["lon"], e["lat"], e["lon"], s["spd"], final_len, int(best_dist), s["itlpc"], e["itlpc"]))

    packed_records = bytearray()
    for rec in records:
        packed_records += struct.pack(
            "<iiBBBBHH",
            rec["lat_e6"], rec["lon_e6"],
            rec["spd"], rec["ctype"], rec["dir_flag"], rec["flags"],
            rec["partner_idx"], rec["sctn_len_m"],
        )

    grid_bytes = struct.pack(f"<{len(grid_offsets)}I", *grid_offsets)
    payload = grid_bytes + bytes(packed_records)
    crc = zlib.crc32(payload) & 0xFFFFFFFF

    header_size = 32
    grid_offset = header_size
    records_offset = header_size + len(grid_bytes)
    header = struct.pack(
        "<4sHHIIHHIII",
        b"TCAM",
        2,              # formatVersion = 2 (includes section partnerIdx & sectionLenM)
        header_size,
        DATASET_DATE,
        stats["kept"],
        GRID_ROWS,
        GRID_COLS,
        grid_offset,
        records_offset,
        crc,
    )
    assert len(header) == 32
    blob = header + payload

    bin_path = os.path.join(out_dir, "cameras_db.bin")
    with open(bin_path, "wb") as f:
        f.write(blob)

    if manifest_path and os.path.exists(manifest_path):
        with open(manifest_path, "r", encoding="utf-8") as mf:
            mdata = json.load(mf)
        old_crc = mdata.get("camdb_crc", "")
        new_crc = f"0x{crc:08X}"
        if new_crc != old_crc or int(mdata.get("camdb_date", 0)) < DATASET_DATE:
            mdata["camdb_date"] = DATASET_DATE
            mdata["camdb_count"] = stats["kept"]
            mdata["camdb_size"] = len(blob)
            mdata["camdb_crc"] = new_crc
            with open(manifest_path, "w", encoding="utf-8") as mf:
                json.dump(mdata, mf, indent=2)
                mf.write("\n")
            print(f"[manifest] updated {manifest_path}: date={DATASET_DATE} crc={new_crc}")
        else:
            print(f"[manifest] unchanged (crc={new_crc})")

    if not write_header:
        return

    h_path = os.path.join(out_dir, "cameras_db.h")
    with open(h_path, "w", encoding="utf-8") as f:
        f.write("// Auto-generated by fetch_and_build_cameras.py — DO NOT EDIT\n")
        f.write(f"// Source: {SOURCE_URL}\n")
        f.write(f"// Dataset date: {DATASET_DATE} | Format v2 | Records: {stats['kept']} | Section pairs: {paired_count} | Size: {len(blob)} bytes | CRC32: 0x{crc:08X}\n")
        f.write("#pragma once\n#include <stdint.h>\n#include <stddef.h>\n#include <pgmspace.h>\n\n")
        f.write(f"static constexpr size_t CAMERAS_DB_BLOB_LEN = {len(blob)};\n")
        f.write("alignas(4) static const uint8_t CAMERAS_DB_BLOB[] PROGMEM = {\n")
        for i in range(0, len(blob), 16):
            chunk = blob[i:i+16]
            f.write("  " + ",".join(f"0x{b:02X}" for b in chunk) + ",\n")
        f.write("};\n")

    print(f"[build] stats: {stats}")
    print(f"[build] types: {type_counts} (1=과속, 2=신호/과속, 3=구간시점, 4=구간종점, 5=다기능)")
    print(f"[build] section pairing: {paired_count}/{len(starts)} starts paired with ends ({len(ends)} ends)")
    print(f"[build] ref_date range: {min(ref_dates)} .. {max(ref_dates)}")
    print(f"[build] blob={len(blob)} bytes ({len(blob)/1024:.1f} KB), grid={len(grid_bytes)}B, records={len(packed_records)}B, crc=0x{crc:08X}")
    print("[build] sample section pairs:")
    for p in sample_pairs:
        print(f"  start[{p[0]}]->end[{p[1]}] ({p[2]:.5f},{p[3]:.5f})->({p[4]:.5f},{p[5]:.5f}) lim={p[6]} len={p[7]}m direct={p[8]}m | {p[9]} -> {p[10]}")

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--fetch", action="store_true", help="Re-download raw JSON from data.go.kr")
    ap.add_argument("--raw", default="raw_cameras.json")
    ap.add_argument("--out-dir", default=".")
    ap.add_argument("--no-header", action="store_true", help="Skip generating cameras_db.h")
    ap.add_argument("--update-manifest", default=None, help="Path to manifest.json to update")
    args = ap.parse_args()
    detected_date = None
    if args.fetch or not os.path.exists(args.raw):
        detected_date = detect_dataset_date(int(datetime.date.today().strftime("%Y%m%d")))
        download_raw(args.raw)
    build_db(args.raw, args.out_dir, write_header=not args.no_header, manifest_path=args.update_manifest, dataset_date=detected_date)

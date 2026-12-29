# Tesla Display Updates

OTA firmware and Korean fixed speed-camera database (`TCAM` v2/v3/v4 binary) for the standalone ESP32-S3 1.43" round AMOLED Tesla display.

- `manifest.json`: Current firmware version/SHA-256 and camera DB date/CRC32 for v2, v3, and v4 formats.
- `cameras_db.bin` (v2): Legacy offline Korean fixed speed-camera + section-enforcement DB.
- `cameras_db_v3.bin` (v3): Adds camera enforcement direction and 768 KB-capped approach polylines (for v2.20–v2.25 boards).
- `cameras_db_v4.bin` (v4): Full-coverage (~97.3%) offline OSM road-matching approach corridors (~550 m upstream, 1 m int16 deltas simplified to 5 m, with bridge/tunnel/layer/oneway metadata) for v2.26+ boards.
- `firmware/`: OTA firmware binaries (no VIN, keys, or personal data).
- `.github/workflows/update-cameras.yml`: Weekly automated rebuild & manifest update.

## Data Attribution & License

- **Road geometry & metadata:** Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), available under the [Open Database License (ODbL 1.0)](https://opendatacommons.org/licenses/odbl/). Derived from the Geofabrik South Korea extract (`south-korea-latest.osm.pbf`). Because `cameras_db_v3.bin` and `cameras_db_v4.bin` contain road-network approach corridors derived from OpenStreetMap data, any public redistribution of these derived binary databases must preserve this attribution and make the derived database (or the script/source used to produce it, `fetch_and_build_cameras.py`) available under ODbL 1.0.
- **Speed camera locations:** Korea Public Data Portal (공공데이터포털, 전국무인교통단속카메라표준데이터, dataset PK `15028200`).

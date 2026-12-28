# Tesla Display Updates

OTA firmware and Korean fixed speed-camera database (`TCAM` v2 binary) for the standalone ESP32-S3 1.43" round AMOLED Tesla display.

- `manifest.json`: Current firmware version/SHA-256 and camera DB date/CRC32.
- `cameras_db.bin`: Offline Korean fixed speed-camera + section-enforcement DB built from Korea Public Data Portal (전국무인교통단속카메라표준데이터, PK 15028200).
- `firmware/`: OTA firmware binaries (no VIN, keys, or personal data).
- `.github/workflows/update-cameras.yml`: Weekly automated rebuild & manifest update.

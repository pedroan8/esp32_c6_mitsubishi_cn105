#!/usr/bin/env python3
"""Build a Zigbee OTA image (.zigbee) from the ESP-IDF firmware binary.

The manufacturer code, image type and file version are read from
main/main.c (OTA_MANUFACTURER_CODE, OTA_IMAGE_TYPE, OTA_FILE_VERSION) so the
image always matches what the firmware reports over Zigbee.

Usage:
    idf.py build
    python create_ota.py                       # writes the image to ./build
    python create_ota.py --out /path/to/zigbee2mqtt/data \
                         --index /path/to/zigbee2mqtt/data/ota_index.json
"""

import argparse
import hashlib
import json
import os
import re
import struct
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
DEFAULT_BIN = os.path.join(ROOT, "build", "esp32_c6_mitsubishi_cn105.bin")
MAIN_C = os.path.join(ROOT, "main", "main.c")
HEADER_STRING = "Mitsubishi CN105 C6"
ZIGBEE_STACK_VERSION = 0x0002  # Zigbee PRO


def read_define(source: str, name: str) -> int:
    match = re.search(rf"#define\s+{name}\s+(0x[0-9A-Fa-f]+|\d+)U?L?\b", source)
    if not match:
        sys.exit(f"error: {name} not found in {MAIN_C}")
    return int(match.group(1), 0)


def build_image(bin_data: bytes, mfg_code: int, image_type: int, file_version: int) -> bytes:
    header_len = 56
    element_header_len = 6
    total_size = header_len + element_header_len + len(bin_data)

    header = struct.pack(
        "<IHHHHHIH32sI",
        0x0BEEF11E,               # OTA upgrade file identifier
        0x0100,                   # Header version
        header_len,               # Header length
        0x0000,                   # Field control (no optional fields)
        mfg_code,                 # Manufacturer code
        image_type,               # Image type
        file_version,             # File version
        ZIGBEE_STACK_VERSION,     # Zigbee stack version
        HEADER_STRING.encode().ljust(32, b"\x00"),
        total_size,               # Total image size
    )
    assert len(header) == header_len

    element = struct.pack("<HI", 0x0000, len(bin_data))  # Tag 0 = upgrade image
    return header + element + bin_data


def update_index(index_path: str, image_path: str, image: bytes,
                 mfg_code: int, image_type: int, file_version: int) -> None:
    entries = []
    if os.path.exists(index_path):
        with open(index_path, encoding="utf-8") as f:
            entries = json.load(f)

    # Keep only images for other devices; replace any previous one for this device.
    entries = [e for e in entries
               if not (e.get("manufacturerCode") == mfg_code and e.get("imageType") == image_type)]

    index_dir = os.path.dirname(os.path.abspath(index_path))
    url = os.path.relpath(os.path.abspath(image_path), index_dir)
    entries.append({
        "fileName": os.path.basename(image_path),
        "fileVersion": file_version,
        "fileSize": len(image),
        "url": url,
        "imageType": image_type,
        "manufacturerCode": mfg_code,
        "sha512": hashlib.sha512(image).hexdigest(),
        "otaHeaderString": HEADER_STRING,
    })

    with open(index_path, "w", encoding="utf-8") as f:
        json.dump(entries, f, indent=2)
        f.write("\n")
    print(f"Updated OTA index: {index_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--bin", default=DEFAULT_BIN, help="firmware binary (default: %(default)s)")
    parser.add_argument("--out", default=os.path.join(ROOT, "build"),
                        help="output directory for the .zigbee file (default: %(default)s)")
    parser.add_argument("--index", help="Zigbee2MQTT OTA index JSON to create/update (optional)")
    args = parser.parse_args()

    with open(MAIN_C, encoding="utf-8") as f:
        source = f.read()
    mfg_code = read_define(source, "OTA_MANUFACTURER_CODE")
    image_type = read_define(source, "OTA_IMAGE_TYPE")
    file_version = read_define(source, "OTA_FILE_VERSION")

    if not os.path.exists(args.bin):
        sys.exit(f"error: firmware binary not found: {args.bin} (run `idf.py build` first)")
    with open(args.bin, "rb") as f:
        image = build_image(f.read(), mfg_code, image_type, file_version)

    os.makedirs(args.out, exist_ok=True)
    filename = f"{mfg_code:04X}-{image_type:04X}-{file_version:08X}-ota-file.zigbee"
    out_path = os.path.join(args.out, filename)
    with open(out_path, "wb") as f:
        f.write(image)

    print(f"Generated {out_path}")
    print(f"  Size:    {len(image)} bytes")
    print(f"  Version: 0x{file_version:08X}")
    print(f"  SHA512:  {hashlib.sha512(image).hexdigest()}")

    if args.index:
        update_index(args.index, out_path, image, mfg_code, image_type, file_version)


if __name__ == "__main__":
    main()

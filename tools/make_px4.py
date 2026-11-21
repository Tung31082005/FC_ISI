#!/usr/bin/env python3
"""
Tiện ích đóng gói Firmware STM32 (.bin) thành định dạng chuẩn PX4 (.px4)
Sử dụng prototype chuẩn của bo px4_fmu-v2 (Board ID: 9) cho Pixhawk 2.4.8.
"""

import sys
import json
import base64
import zlib
import time
from pathlib import Path

def make_px4(bin_path: str, out_px4_path: str = None, board_id: int = 9, summary: str = "PX4FMUv2", desc_text: str = "Custom Flight Controller Firmware"):
    bin_file = Path(bin_path)
    if not bin_file.exists():
        print(f"Error: File '{bin_path}' không tồn tại!", file=sys.stderr)
        sys.exit(1)

    if out_px4_path is None:
        out_px4_path = bin_file.with_suffix('.px4')
    else:
        out_px4_path = Path(out_px4_path)

    bin_data = bin_file.read_bytes()

    proto = {
        "board_id": board_id,
        "magic": "PX4FWv1",
        "description": desc_text,
        "image": base64.b64encode(zlib.compress(bin_data, 9)).decode('utf-8'),
        "build_time": int(time.time()),
        "summary": summary,
        "version": "1.0",
        "image_size": len(bin_data),
        "image_maxsize": 1032192,
        "git_identity": "custom-px4-firmware",
        "board_revision": 0
    }

    out_px4_path.write_text(json.dumps(proto, indent=4), encoding='utf-8')
    print(f"[OK] Đã đóng gói thành công file: {out_px4_path} ({len(bin_data)} bytes Flash)")

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Sử dụng: python make_px4.py <input.bin> [output.px4]")
        sys.exit(1)
    
    bin_p = sys.argv[1]
    out_p = sys.argv[2] if len(sys.argv) > 2 else None
    make_px4(bin_p, out_p)

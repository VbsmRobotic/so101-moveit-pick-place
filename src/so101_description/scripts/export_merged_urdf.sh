#!/usr/bin/env bash
# Export merged SO101 URDF for MoveIt Setup Assistant (same merge as display.launch.py).
# Usage:
#   ./export_merged_urdf.sh [none|eye_in_hand|overhead|both]
# Author: Vahid Behtaji <vahidbehtaji2013@gmail.com>

set -eo pipefail

CAMERA_MODE="${1:-none}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd "${PKG_DIR}/../.." && pwd)"
OUT_DIR="${PKG_DIR}/urdf/export"
VENDOR_URDF="${PKG_DIR}/urdf/vendor/so101_new_calib.urdf"
EXTRAS_XACRO="${PKG_DIR}/urdf/so101_extras.urdf.xacro"

if [[ ! -f "${VENDOR_URDF}" ]]; then
  VENDOR_URDF="${WS_ROOT}/install/so101_description/share/so101_description/urdf/vendor/so101_new_calib.urdf"
fi

source /opt/ros/humble/setup.bash
if [[ -f "${WS_ROOT}/install/setup.bash" ]]; then
  source "${WS_ROOT}/install/setup.bash"
fi

mkdir -p "${OUT_DIR}"

python3 << PY
import re
import subprocess
from pathlib import Path

camera_mode = "${CAMERA_MODE}"
vendor_path = Path("${VENDOR_URDF}")
extras_xacro = Path("${EXTRAS_XACRO}")
out_dir = Path("${OUT_DIR}")

def strip_robot(xml: str) -> str:
    xml = re.sub(r"<\?xml[^>]*\?>\s*", "", xml)
    xml = re.sub(r"<robot[^>]*>\s*", "", xml, count=1)
    xml = re.sub(r"\s*</robot>\s*$", "", xml)
    return xml.strip()

vendor = vendor_path.read_text(encoding="utf-8").replace(
    'filename="assets/', 'filename="package://so101_description/meshes/'
)
extras = subprocess.check_output(
    ["xacro", str(extras_xacro), f"camera_mode:={camera_mode}"],
    text=True,
)
merged = (
    '<?xml version="1.0"?>\n'
    f'<robot name="so101_with_cameras">\n'
    f"{strip_robot(extras)}\n"
    f"{strip_robot(vendor)}\n"
    "</robot>\n"
)
out_file = out_dir / f"so101_for_moveit_{camera_mode}.urdf"
out_file.write_text(merged, encoding="utf-8")
print(f"Wrote {out_file}")
PY

check_urdf "${OUT_DIR}/so101_for_moveit_${CAMERA_MODE}.urdf"
echo "OK: ${OUT_DIR}/so101_for_moveit_${CAMERA_MODE}.urdf"

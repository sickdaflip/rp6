#!/usr/bin/env bash
# Build all RP6 Robot Base example programs and assemble the web loader site.
# Usage: scripts/build-site.sh [output-dir]
# SPDX-License-Identifier: MIT
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${1:-$ROOT/_site}"
EXAMPLES="$ROOT/RP6Examples_20120725f/RP6BASE_EXAMPLES"

rm -rf "$OUT"
mkdir -p "$OUT/firmware"
cp -r "$ROOT/web/." "$OUT/"

for dir in "$EXAMPLES"/*/; do
  name="$(basename "$dir")"
  [ "$name" = "RP6Lib" ] && continue
  [ -f "$dir/makefile" ] || continue
  echo "Building $name"
  make -s -C "$dir" clean >/dev/null 2>&1 || true
  make -s -C "$dir"
  hex="$(find "$dir" -maxdepth 1 -name '*.hex' ! -name '*eep*' | head -n 1)"
  if [ -z "$hex" ]; then
    echo "No hex file produced for $name" >&2
    exit 1
  fi
  cp "$hex" "$OUT/firmware/$name.hex"
done

echo "Building bootloader"
make -s -C "$ROOT/bootloader" clean all
cp "$ROOT/bootloader/rp6base_boot.hex" "$OUT/firmware/RP6Base_BOOTLOADER.hex"

python3 - "$OUT/firmware" <<'PY'
import json, os, re, sys, datetime

fw_dir = sys.argv[1]
programs = []
for file in sorted(os.listdir(fw_dir)):
    if not file.endswith('.hex'):
        continue
    pid = file[:-4]
    size = 0
    with open(os.path.join(fw_dir, file)) as fh:
        for line in fh:
            line = line.strip()
            if line.startswith(':') and line[7:9] == '00':
                size += int(line[1:3], 16)
    if pid == 'RP6Base_BOOTLOADER':
        group, title = 'Bootloader', 'RP6 Base Bootloader (ISP only)'
    elif pid == 'RP6Base_OVERDRIVE':
        group, title = 'Custom', 'RP6 OVERDRIVE'
    elif pid == 'RP6Base_LIGHTHUNTER':
        group, title = 'Custom', 'RP6 LightHunter'
    elif pid == 'RP6Base_SELFTEST':
        group, title = 'Self test', 'RP6 Base Self Test'
    elif pid.startswith('RP6Base_I2C'):
        group, title = 'I2C', pid.replace('RP6Base_', '').replace('_', ' ')
    else:
        group = 'Examples'
        title = re.sub(r'^Example_(\d+)_', r'\1 ', pid).replace('_', ' ')
    programs.append({'id': pid, 'title': title, 'group': group, 'file': file, 'bytes': size})

order = {'Custom': 0, 'Self test': 1, 'Examples': 2, 'I2C': 3, 'Bootloader': 4}
programs.sort(key=lambda p: (order.get(p['group'], 9), p['id']))
manifest = {
    'generated': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
    'programs': programs,
}
with open(os.path.join(fw_dir, 'manifest.json'), 'w') as fh:
    json.dump(manifest, fh, indent=2)
print(f"{len(programs)} programs written to manifest")
PY

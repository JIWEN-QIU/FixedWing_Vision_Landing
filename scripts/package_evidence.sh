#!/bin/bash
# Package evidence bundle + current SDF triad + airframe init for a completed SITL run.
# Usage: ./package_evidence.sh <evidence-run-dir> [output-name-prefix]
#
# Example:
#   ./package_evidence.sh .omx/evidence/native-sdf-recovery/project-v2-claude-20260730T140608Z pwm-fix
#   → Desktop/pwm-fix-evidence-20260730.tar.gz

set -euo pipefail

EVIDENCE_DIR="${1:?Usage: $0 <evidence-run-dir> [output-name-prefix]}"
PREFIX="${2:-$(basename "$EVIDENCE_DIR")}"

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DESKTOP="${HOME}/Desktop"

MODEL_DIR="${REPO_ROOT}/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane"
AIRFRAME_INIT="${REPO_ROOT}/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/1030_gazebo-classic_plane"
OUTPUT="${DESKTOP}/${PREFIX}-evidence-$(date -u +%Y%m%dT%H%M%SZ).tar.gz"

# Validate
if [ ! -d "$EVIDENCE_DIR" ]; then
    echo "ERROR: evidence directory not found: $EVIDENCE_DIR" >&2
    exit 1
fi
if [ ! -f "$MODEL_DIR/phase3_steerable_plane.sdf" ]; then
    echo "ERROR: SDF triad not found at $MODEL_DIR" >&2
    exit 1
fi

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

BUNDLE="$TMP/$(basename "$EVIDENCE_DIR")"

# Copy evidence
cp -r "$EVIDENCE_DIR" "$BUNDLE"

# Copy triad + airframe
mkdir -p "$BUNDLE/triad"
cp "$MODEL_DIR/phase3_steerable_plane.sdf.jinja" "$BUNDLE/triad/"
cp "$MODEL_DIR/phase3_steerable_plane.sdf" "$BUNDLE/triad/"
cp "$MODEL_DIR/phase3_steerable_plane.sdf.last_generated" "$BUNDLE/triad/"
if [ -f "$AIRFRAME_INIT" ]; then
    cp "$AIRFRAME_INIT" "$BUNDLE/triad/"
fi

# Compute triad hashes
python3 -c "
import hashlib
B='$BUNDLE/triad'
hashes = []
for n in ['phase3_steerable_plane.sdf.jinja','phase3_steerable_plane.sdf','phase3_steerable_plane.sdf.last_generated']:
    h = hashlib.sha256(open(f'{B}/{n}','rb').read()).hexdigest()
    hashes.append(h)
    print(f'{n}: {h}')
combined = hashlib.sha256(('\n'.join(hashes)+'\n').encode('ascii')).hexdigest()
print(f'combined: {combined}')
open(f'{B}/TRIAD_SHA256.txt','w').write(combined)
" > "$BUNDLE/triad/TRIAD_SHA256.txt" 2>/dev/null || true

# Create archive
cd "$TMP" && tar -czf "$OUTPUT" "$(basename "$BUNDLE")"

echo "Packaged: $(basename "$OUTPUT")"
ls -lh "$OUTPUT"

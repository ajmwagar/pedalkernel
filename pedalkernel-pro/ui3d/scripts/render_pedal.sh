#!/usr/bin/env bash
set -euo pipefail

PEDAL="${1:-tube_screamer}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCENE="$ROOT/blender/pedals/${PEDAL}/${PEDAL}.blend"
OUT="$ROOT/exports"

if ! command -v blender >/dev/null 2>&1; then
  echo "ERROR: blender not found" >&2
  exit 1
fi

if [[ ! -f "$SCENE" ]]; then
  echo "ERROR: scene not found: $SCENE" >&2
  echo "Create it (see README/PIPELINE.md)." >&2
  exit 1
fi

for SCALE in 1 2; do
  blender -b "$SCENE" --python "$ROOT/render/render_pedal.py" -- \
    --pedal "$PEDAL" --outdir "$OUT" --scale "$SCALE" --samples 64 --denoise

done

echo "Done. See $OUT/gui and $OUT/marketing"

#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/exports/meshes/enclosures"
SCAD="$ROOT/openscad/enclosures/enclosure_lib.scad"

mkdir -p "$OUT"

if ! command -v openscad >/dev/null 2>&1; then
  echo "ERROR: openscad not found. Install it (apt install openscad)." >&2
  exit 1
fi

for S in 1590B 125B 1590BB 1590A; do
  echo "[gen] $S"
  openscad -o "$OUT/enclosure_${S}.stl" -D "size=\"$S\"" "$SCAD"
done

echo "Wrote: $OUT/*.stl"

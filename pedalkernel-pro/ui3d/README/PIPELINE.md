# PedalKernel photoreal UI3D pipeline (Blender + OpenSCAD)

Source of truth for runtime UI format: `pedalkernel-vst/DESIGN-UI.md`.

This folder (private, `pedalkernel-pro`) contains the **reproducible generation pipeline** for GUI assets:
- OpenSCAD generates enclosure geometry (STL)
- Blender imports geometry, applies PBR materials, places hardware assets, and renders:
  - GUI background PNGs (top-down ortho)
  - optional angled glamour/marketing PNGs
  - optional knob filmstrips and LED on/off sprites

## Prereqs

- Blender 3.4+ (CPU only)
- OpenSCAD (for geometry generation)

On Debian/Ubuntu:

```bash
sudo apt-get update
sudo apt-get install -y openscad
```

## Quickstart: render example Tube Screamer

```bash
cd /home/ajmwagar/src/pedalkernel/pedalkernel-pro/ui3d

# 1) Generate enclosure meshes (STL)
./scripts/gen_enclosures.sh

# 2) Render (headless) backgrounds at 1x and 2x
./scripts/render_pedal.sh tube_screamer

# Outputs:
# exports/gui/enclosures/tube_screamer_bg@1x.png
# exports/gui/enclosures/tube_screamer_bg@2x.png
# exports/marketing/tube_screamer_glamour@2x.png
```

## Conventions

- Units: **mm** in OpenSCAD and Blender scene.
- Coordinate system for placement:
  - X right, Y up (towards top of pedal), Z up.
  - The enclosure top face is near Z=0; hardware sits in +Z.

## Outputs mapping to plugin assets

Final GUI assets are copied into `pedalkernel-vst/assets/`:

```bash
rsync -av --delete \
  /home/ajmwagar/src/pedalkernel/pedalkernel-pro/ui3d/exports/gui/ \
  /home/ajmwagar/src/pedalkernel/pedalkernel-vst/assets/
```

File naming matches `DESIGN-UI.md`:
- Enclosures: `enclosures/<skin>_bg@1x.png`, `...@2x.png`
- Knob filmstrips: `filmstrips/<knob>_<color>_<frames>f_<size>@2x.png`
- LEDs: `leds/led_<color>_{on,off}@2x.png`

See `scripts/` for build commands.

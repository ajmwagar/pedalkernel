# render_pedal.py - headless Blender renderer for PedalKernel UI assets
# Usage:
#   blender -b <scene.blend> --python render_pedal.py -- --pedal tube_screamer --outdir /path --scale 1

import bpy
import argparse
import os


def set_cycles_cpu():
    bpy.context.scene.render.engine = 'CYCLES'
    prefs = bpy.context.preferences
    cycles = prefs.addons['cycles'].preferences
    cycles.compute_device_type = 'NONE'
    bpy.context.scene.cycles.device = 'CPU'


def find_camera(name):
    cam = bpy.data.objects.get(name)
    if cam and cam.type == 'CAMERA':
        return cam
    raise SystemExit(f"Camera not found: {name}")


def render_still(out_path):
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)


def main():
    argv = []
    if '--' in os.sys.argv:
        argv = os.sys.argv[os.sys.argv.index('--') + 1:]

    ap = argparse.ArgumentParser()
    ap.add_argument('--pedal', required=True)
    ap.add_argument('--outdir', required=True)
    ap.add_argument('--scale', type=int, choices=[1,2], default=2)
    ap.add_argument('--samples', type=int, default=64)
    ap.add_argument('--denoise', action='store_true')
    args = ap.parse_args(argv)

    set_cycles_cpu()

    scn = bpy.context.scene
    scn.cycles.samples = args.samples
    scn.cycles.use_adaptive_sampling = True
    scn.render.image_settings.file_format = 'PNG'
    scn.render.image_settings.color_mode = 'RGBA'
    scn.render.film_transparent = True

    if args.denoise:
        scn.cycles.use_denoising = True

    # Expect cameras: GUI_ORTHO and GLAMOUR
    gui_cam = find_camera('GUI_ORTHO')
    glam_cam = bpy.data.objects.get('GLAMOUR')

    # Resolution convention: base GUI is 400x700 @1x
    base_w, base_h = 400, 700
    scn.render.resolution_x = base_w * args.scale
    scn.render.resolution_y = base_h * args.scale
    scn.render.resolution_percentage = 100

    # GUI background render
    scn.camera = gui_cam
    render_still(os.path.join(args.outdir, 'gui', 'enclosures', f"{args.pedal}_bg@{args.scale}x.png"))

    # Glamour shot (optional) at square-ish
    if glam_cam and glam_cam.type == 'CAMERA':
        scn.camera = glam_cam
        scn.render.resolution_x = 900 * args.scale
        scn.render.resolution_y = 900 * args.scale
        render_still(os.path.join(args.outdir, 'marketing', f"{args.pedal}_glamour@{args.scale}x.png"))


if __name__ == '__main__':
    main()

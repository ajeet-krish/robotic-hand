#!/usr/bin/env python3
"""Render frames from animation/build/hand_reveal.blend.

Usage:
  blender -b animation/build/hand_reveal.blend --python animation/scripts/render.py -- \
      --out animation/build/frames --scale 100 [--frames 1,120,300] [--start 1 --end 720]

Writes <out>/####.png (4-digit frame numbers).
"""

import argparse
import sys
import time
from pathlib import Path

import bpy

argv = sys.argv
argv = argv[argv.index("--") + 1 :] if "--" in argv else []
ap = argparse.ArgumentParser()
ap.add_argument("--out", default="animation/build/frames")
ap.add_argument("--scale", type=float, default=100.0)
ap.add_argument("--frames", default="")
ap.add_argument("--start", type=int, default=1)
ap.add_argument("--end", type=int, default=0)
ap.add_argument("--samples", type=int, default=0)
ap.add_argument("--engine", default="")
ap.add_argument("--skip-existing", action="store_true")
args = ap.parse_args(argv)

sc = bpy.context.scene
if args.engine:
    sc.render.engine = args.engine
sc.render.resolution_percentage = int(round(args.scale))
if args.samples > 0:
    if sc.render.engine == "CYCLES":
        sc.cycles.samples = args.samples
    else:
        sc.eevee.taa_render_samples = args.samples

out_dir = Path(args.out)
out_dir.mkdir(parents=True, exist_ok=True)

if args.frames:
    frames = [int(x) for x in args.frames.split(",") if x.strip()]
else:
    end = args.end if args.end > 0 else sc.frame_end
    frames = list(range(args.start, end + 1))

t0 = time.time()
done = 0
for f in frames:
    dest = out_dir / f"{f:04d}.png"
    if args.skip_existing and dest.is_file() and dest.stat().st_size > 1000:
        continue
    t1 = time.time()
    sc.frame_set(f)
    sc.render.filepath = str(dest)
    bpy.ops.render.render(write_still=True)
    done += 1
    print(f"frame {f} rendered in {time.time() - t1:.2f}s -> {dest}", flush=True)
print(f"rendered {done} frames in {time.time() - t0:.1f}s")

#!/usr/bin/env python3
"""Generate the two dark-studio equirectangular environments used by Blender.

  studio_lights.png   lighting/reflection environment: softboxes and rim strips
  studio_backdrop.png what the camera sees behind the product: near-black gradient

Run: python3 animation/scripts/make_env.py
"""

import numpy as np
from pathlib import Path
from PIL import Image, ImageFilter

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "animation" / "assets" / "env"
W, H = 1024, 512


def box_layer(
    cx, cy, sx, sy, value, tint=(1.0, 1.0, 1.0), soft=14, halo=0.35, angle=0.0
):
    """Soft rounded-rectangle light in equirect uv space (cx, cy, sx, sy in pixels)."""
    yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
    x = xx - cx
    y = yy - cy
    if angle:
        c, s = np.cos(angle), np.sin(angle)
        x, y = c * x + s * y, -s * x + c * y
    dx = np.maximum(np.abs(x) - sx / 2, 0.0)
    dy = np.maximum(np.abs(y) - sy / 2, 0.0)
    d = np.sqrt(dx * dx + dy * dy)
    core = np.exp(-((d / soft) ** 2))
    wide = np.exp(-((d / (soft * 6)) ** 2)) * halo
    m = np.clip(core + wide, 0.0, 1.0) * value
    return m[..., None] * np.array(tint, dtype=np.float32)[None, None, :]


def build_lights():
    # base: faint cool ambient gradient, darker toward the nadir
    yy = np.linspace(0, 1, H, dtype=np.float32)[:, None]
    base = np.zeros((H, W, 3), dtype=np.float32)
    base[..., 0] = 11.0
    base[..., 1] = 14.0
    base[..., 2] = 19.0
    horizon = np.exp(-(((yy - 0.48) / 0.22) ** 2))
    base *= 0.55 + 0.75 * horizon[..., None]
    img = base.copy()
    # large key softbox, upper left of the palmar view
    img += box_layer(
        330, 150, 150, 210, 255, tint=(1.0, 0.975, 0.94), soft=16, halo=0.20
    )
    # overhead softbox
    img += box_layer(520, 34, 260, 46, 190, tint=(0.94, 0.97, 1.0), soft=12, halo=0.25)
    # rim strips behind right and left
    img += box_layer(852, 190, 20, 240, 245, tint=(0.85, 0.92, 1.0), soft=8, halo=0.35)
    img += box_layer(700, 210, 16, 200, 190, tint=(0.82, 0.90, 1.0), soft=8, halo=0.30)
    # soft cool fill on the right
    img += box_layer(625, 290, 110, 150, 70, tint=(0.86, 0.92, 1.0), soft=30, halo=0.30)
    # small warm floor bounce
    img += box_layer(420, 420, 300, 90, 26, tint=(1.0, 0.96, 0.90), soft=40, halo=0.15)
    img = np.clip(img, 0, 255).astype(np.uint8)
    Image.fromarray(img, "RGB").filter(ImageFilter.GaussianBlur(0.6)).save(
        OUT / "studio_lights.png"
    )


def build_backdrop():
    yy = np.linspace(0, 1, H, dtype=np.float32)[:, None]
    # recessive gradient: near-black with a faint lifted band around the horizon
    band = np.exp(-(((yy - 0.50) / 0.16) ** 2))
    lower = np.exp(-(((yy - 0.62) / 0.10) ** 2))
    r = 4.0 + 10.0 * band + 5.0 * lower
    g = 5.5 + 13.5 * band + 7.0 * lower
    b = 8.0 + 19.0 * band + 10.0 * lower
    img = np.zeros((H, W, 3), dtype=np.float32)
    img[..., 0] = r
    img[..., 1] = g
    img[..., 2] = b
    # gentle horizontal falloff so the backdrop reads as a deep studio void
    xx = np.linspace(-1, 1, W, dtype=np.float32)[None, :]
    img *= 1.0 - 0.18 * np.abs(xx)[..., None] ** 1.6
    img = np.clip(img, 0, 255).astype(np.uint8)
    Image.fromarray(img, "RGB").filter(ImageFilter.GaussianBlur(1.0)).save(
        OUT / "studio_backdrop.png"
    )


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    build_lights()
    build_backdrop()
    for f in ("studio_lights.png", "studio_backdrop.png"):
        print((OUT / f).name, (OUT / f).stat().st_size, "bytes")

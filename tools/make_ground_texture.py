#!/usr/bin/env python3
"""Generate the tileable ground texture used by models/fpv_ground (procedural, no external assets).

Grass with clumps, dry patches and bare soil, built from periodic noise (white noise filtered in
the frequency domain is periodic by construction, so the texture tiles seamlessly). One tile is
meant to cover 25 x 25 m; at 1024 px that is ~2.4 cm per pixel, about what the FPV camera
resolves a few metres below the quad.

    python tools/make_ground_texture.py [--size 1024] [--seed 7] [--out PATH]
"""
import argparse
import os

import cv2
import numpy as np


def periodic_noise(n, rng, wavelength_px, beta=2.0):
    """Tileable fractal noise in [0, 1]: power spectrum ~ 1/f^beta, nothing coarser than
    `wavelength_px` (so a 'macro' layer has no structure larger than the tile can carry)."""
    fx = np.fft.fftfreq(n)[:, None]
    fy = np.fft.fftfreq(n)[None, :]
    f = np.sqrt(fx * fx + fy * fy)
    f[0, 0] = 1.0
    amp = f ** (-beta / 2.0)
    amp[f < 1.0 / wavelength_px] = 0.0          # cut wavelengths longer than requested
    amp[0, 0] = 0.0
    phase = np.exp(2j * np.pi * rng.random((n, n)))
    field = np.real(np.fft.ifft2(amp * phase))
    field -= field.min()
    return field / field.max()


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def make(n, seed):
    rng = np.random.default_rng(seed)
    px_per_m = n / 25.0
    macro = periodic_noise(n, rng, 8.0 * px_per_m)          # patches, several metres
    macro2 = periodic_noise(n, rng, 5.0 * px_per_m)
    clumps = periodic_noise(n, rng, 0.8 * px_per_m, 1.6)    # grass clumps, ~decimetres
    grain = periodic_noise(n, rng, 0.08 * px_per_m, 1.0)    # blades / pebbles

    # Colours in RGB, 0..1.
    grass_dark = np.array([0.20, 0.33, 0.12])
    grass_light = np.array([0.40, 0.55, 0.20])
    dry = np.array([0.58, 0.55, 0.32])
    soil = np.array([0.42, 0.33, 0.22])

    g = (0.65 * clumps + 0.35 * grain)[..., None]
    img = grass_dark + (grass_light - grass_dark) * np.clip(1.4 * g - 0.2, 0, 1)
    lush = smoothstep(0.25, 0.55, macro2)[..., None]            # darker, denser grass zones
    img = img * (0.72 + 0.28 * lush)
    dry_mask = smoothstep(0.45, 0.65, macro)[..., None] * (0.55 + 0.45 * clumps[..., None])
    img = img * (1 - dry_mask) + (dry * (0.8 + 0.4 * grain[..., None])) * dry_mask
    soil_mask = smoothstep(0.62, 0.72, macro2)[..., None] * smoothstep(0.3, 0.55, clumps)[..., None]
    img = img * (1 - soil_mask) + (soil * (0.75 + 0.5 * grain[..., None])) * soil_mask
    img *= (0.8 + 0.35 * macro)[..., None]                  # large-scale shading
    img = np.clip(img, 0, 1)
    return (img[..., ::-1] * 255).astype(np.uint8)           # BGR for OpenCV


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    default_out = os.path.join(here, "..", "models", "fpv_ground", "materials", "textures",
                               "grass.jpg")
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--size", type=int, default=1024)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", default=default_out)
    args = ap.parse_args()
    img = make(args.size, args.seed)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    cv2.imwrite(args.out, img, [cv2.IMWRITE_JPEG_QUALITY, 88])
    print("wrote", os.path.abspath(args.out), img.shape)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Generate a high-contrast textured ground plane image for Gazebo indoor simulation.
Optimized for PMW3901 optical flow tracking:
- Alternating high-contrast black/white checkerboard base
- High-frequency pseudorandom texture noise to provide gradient features at all altitudes
- 1-meter and 5-meter grid coordinate lines
- Takeoff landing target pad at center (0, 0)
- NTM circular waypoint target track (radius 1.7m)
- Corner fiducials and geometric feature markers
"""

import os
import numpy as np
from PIL import Image, ImageDraw

def generate_texture(output_path, size=2048):
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    img = Image.new('RGB', (size, size), color=(240, 240, 240))
    draw = ImageDraw.Draw(img)

    # 1. Base checkerboard pattern (64x64 pixel cells, ~64cm per square in 20m x 20m arena)
    cell_size = 64
    for y in range(0, size, cell_size):
        for x in range(0, size, cell_size):
            if ((x // cell_size) + (y // cell_size)) % 2 == 1:
                draw.rectangle([x, y, x + cell_size - 1, y + cell_size - 1], fill=(15, 15, 20))
            else:
                draw.rectangle([x, y, x + cell_size - 1, y + cell_size - 1], fill=(240, 240, 245))

    # 2. Add high-frequency Gaussian-like noise for micro-contrast at close range (<30cm)
    np_img = np.array(img, dtype=np.int16)
    noise = np.random.randint(-30, 31, (size, size, 3), dtype=np.int16)
    np_img = np.clip(np_img + noise, 0, 255).astype(np.uint8)
    img = Image.fromarray(np_img)
    draw = ImageDraw.Draw(img)

    # 3. Draw coordinate grid lines every 100 pixels (~1 meter)
    cx, cy = size // 2, size // 2
    for i in range(0, size, 100):
        draw.line([(i, 0), (i, size)], fill=(0, 160, 255), width=2)
        draw.line([(0, i), (size, i)], fill=(0, 160, 255), width=2)

    # Major axes (X: Red, Y: Green)
    draw.line([(cx, 0), (cx, size)], fill=(0, 230, 0), width=6)
    draw.line([(0, cy), (size, cy)], fill=(230, 0, 0), width=6)

    # 4. Takeoff Landing Pad (Concentric rings at origin)
    draw.ellipse([cx - 40, cy - 40, cx + 40, cy + 40], outline=(255, 215, 0), width=5)
    draw.ellipse([cx - 80, cy - 80, cx + 80, cy + 80], outline=(255, 215, 0), width=5)
    draw.ellipse([cx - 150, cy - 150, cx + 150, cy + 150], outline=(255, 50, 50), width=6)

    # Central 'H' landing target
    draw.line([(cx - 25, cy - 25), (cx - 25, cy + 25)], fill=(255, 215, 0), width=8)
    draw.line([(cx + 25, cy - 25), (cx + 25, cy + 25)], fill=(255, 215, 0), width=8)
    draw.line([(cx - 25, cy), (cx + 25, cy)], fill=(255, 215, 0), width=8)

    # 5. Waypoint Trajectory Target Circle (Radius = 1.7m = 170 pixels)
    r_waypoint = 170
    draw.ellipse([cx - r_waypoint, cy - r_waypoint, cx + r_waypoint, cy + r_waypoint], outline=(0, 255, 255), width=4)

    # 6. Waypoint crosshairs and markers around the circle
    for angle in np.linspace(0, 2 * np.pi, 12, endpoint=False):
        px = int(cx + r_waypoint * np.cos(angle))
        py = int(cy + r_waypoint * np.sin(angle))
        draw.ellipse([px - 15, py - 15, px + 15, py + 15], fill=(255, 255, 0), outline=(0, 0, 0), width=2)
        draw.line([(px - 20, py), (px + 20, py)], fill=(0, 0, 0), width=3)
        draw.line([(px, py - 20), (px, py + 20)], fill=(0, 0, 0), width=3)

    # 7. Add peripheral high-contrast geometric tags
    for gx in range(200, size, 400):
        for gy in range(200, size, 400):
            if abs(gx - cx) < 200 and abs(gy - cy) < 200:
                continue
            draw.rectangle([gx - 35, gy - 35, gx + 35, gy + 35], fill=(0, 0, 0))
            draw.rectangle([gx - 25, gy - 25, gx + 25, gy + 25], fill=(255, 255, 255))
            draw.rectangle([gx - 12, gy - 12, gx + 12, gy + 12], fill=(255, 200, 0))

    img.save(output_path)
    print(f"Generated floor texture at {output_path} ({os.path.getsize(output_path)} bytes)")

if __name__ == "__main__":
    out = os.path.expanduser("~/ntm_drone_sim/worlds/materials/textures/indoor_floor_texture.png")
    generate_texture(out)

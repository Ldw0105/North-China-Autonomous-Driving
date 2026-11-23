#!/usr/bin/env python3
"""Generate a separate ordinary-track config from four measured ground points.

Never opens camera/serial or starts icar. Measurements JSON must contain:
image_size [width,height], image_points [far-left,far-right,near-left,near-right],
road_width_cm, near_distance_cm, far_distance_cm, vehicle_centered true.
Coordinates refer to the frozen raw image; distances start at the front axle.
"""
import argparse
import json
import math
from pathlib import Path
import cv2
import numpy as np


def build(config, measured):
    if measured.get("vehicle_centered") is not True:
        raise ValueError("Confirm front axle center is on the straight road center before calibration")
    if any(element != -1 for element in config["elem_order"]):
        raise ValueError("Measured geometry currently supports ordinary tracking only")
    width, height = measured["image_size"]
    if not all(math.isfinite(v) and v > 0 for v in (width, height)) or abs(width/height - 4/3) > .02:
        raise ValueError("Frozen raw image must be 4:3")
    road = float(measured["road_width_cm"]) / 100
    near = float(measured["near_distance_cm"]) / 100
    far = float(measured["far_distance_cm"]) / 100
    ppm = float(measured.get("pixels_per_meter", 222.222))
    if not all(math.isfinite(v) for v in (road, near, far, ppm)) or not (.1 <= road <= 2 and 0 < near < far and 50 <= ppm <= 500):
        raise ValueError("Invalid measured dimensions")
    origin_x, origin_y = 160., 228.
    image = np.asarray(measured["image_points"], dtype=np.float32)
    if image.shape != (4, 2) or not np.isfinite(image).all():
        raise ValueError("Provide four finite [x,y] image points")
    if (image < 0).any() or (image[:,0] >= width).any() or (image[:,1] >= height).any():
        raise ValueError("Image point outside frozen image")
    image = image * np.array([320/width, 240/height], dtype=np.float32)
    ground = np.array([[origin_x-road*ppm/2, origin_y-far*ppm],
                       [origin_x+road*ppm/2, origin_y-far*ppm],
                       [origin_x-road*ppm/2, origin_y-near*ppm],
                       [origin_x+road*ppm/2, origin_y-near*ppm]], dtype=np.float32)
    for quad in (image, ground):
        contour = quad[[0,1,3,2]]
        if not cv2.isContourConvex(contour) or abs(cv2.contourArea(contour)) < 25:
            raise ValueError("Four points must form a nondegenerate convex quadrilateral in the stated order")
        if (quad < 0).any() or (quad[:,0] > 319).any() or (quad[:,1] > 239).any():
            raise ValueError("Mapped points leave the ground plane; select a smaller pixels_per_meter")
    transform = cv2.getPerspectiveTransform(image, ground)
    if not np.isfinite(transform).all() or abs(np.linalg.det(transform)) < 1e-12:
        raise ValueError("Degenerate perspective transform")
    result = json.loads(json.dumps(config))
    result["track_geometry"] = dict(image_points=image.tolist(), ground_points=ground.tolist(),
                                    road_width_m=road, pixels_per_meter=ppm,
                                    vehicle_origin_x=origin_x, vehicle_origin_y=origin_y,
                                    evidence=measured)
    result["serial"]["motion_enabled"] = False
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config")
    parser.add_argument("measurements")
    parser.add_argument("output")
    args = parser.parse_args()
    config_path, measured_path, output = map(Path, (args.config, args.measurements, args.output))
    if output.resolve() in (config_path.resolve(), measured_path.resolve()) or output.exists():
        parser.error("Output must be a new separate config file")
    config = build(json.loads(config_path.read_text()), json.loads(measured_path.read_text()))
    output.write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n")
    print("Created preview candidate:", output)
    print("Verify frozen image replay and live stationary preview before adopting it.")


if __name__ == "__main__":
    main()

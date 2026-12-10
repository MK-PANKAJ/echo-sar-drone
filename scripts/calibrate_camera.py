#!/usr/bin/env python3
"""
ECHO-SAR Camera Lens Distortion Calibration Script
====================================================
Calibrates the RPi Camera Module 3 / Arducam IMX477 using a
checkerboard target to compute:

    Camera intrinsic matrix K:
        [[fx,  0, cx],
         [ 0, fy, cy],
         [ 0,  0,  1]]

    Distortion coefficients D:
        [k1, k2, p1, p2, k3]  (radial + tangential)

These parameters are used by:
    - GeoLocalizer (geo_localizer.py) for accurate pixel→latlon
    - ImageUndistorter for pre-processing frames before detection
    - LocateAnything/YOLO inference (better accuracy with undistorted frames)

Usage:
    # Collect calibration frames interactively:
    python3 scripts/calibrate_camera.py --capture

    # Calibrate from existing images in a directory:
    python3 scripts/calibrate_camera.py --images ./calibration_images/

    # Both steps:
    python3 scripts/calibrate_camera.py --capture --images ./calibration_images/

Output:
    configs/camera_calibration.yaml  ← loaded by GeoLocalizer at runtime

Checkerboard:
    Print a 9×6 inner-corner checkerboard on A4 paper.
    Measure square size precisely (default: 25mm).
    Hold board at various distances (0.5m–3m) and angles.
    Minimum 20 images, ideally 40+.
    Cover all image regions: corners, edges, centre.

Tips for good calibration:
    ✓ Fill frame corners with the board (most important region)
    ✓ Vary board tilt angle (roll, pitch, yaw)
    ✓ Good even lighting — avoid harsh shadows
    ✓ Target reprojection error < 0.5px (excellent), < 1.0px (acceptable)
"""

import argparse
import os
import sys
import time
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import yaml


# ── Checkerboard configuration ────────────────────────────────────────────────
DEFAULT_BOARD_ROWS = 6        # Inner corners (rows)
DEFAULT_BOARD_COLS = 9        # Inner corners (columns)
DEFAULT_SQUARE_SIZE_MM = 25   # Physical square size in millimetres


def capture_calibration_images(
    output_dir: Path,
    board_rows: int,
    board_cols: int,
    n_images: int = 40,
    camera_index: int = 0,
) -> list[Path]:
    """
    Interactive image capture from live camera.

    Press SPACE to capture a frame when checkerboard is detected.
    Press 'q' to finish early.

    Args:
        output_dir: Directory to save captured frames.
        board_rows, board_cols: Inner checkerboard corners.
        n_images: Target number of frames to capture.
        camera_index: OpenCV camera index.

    Returns:
        List of saved image paths.
    """
    output_dir.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        print(f"❌ Cannot open camera {camera_index}.")
        return []

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    criteria = cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001
    saved: list[Path] = []
    print(f"📷 Capturing calibration images. Target: {n_images} frames.")
    print("   Press SPACE to capture, 'q' to quit.")

    while len(saved) < n_images:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, (board_cols, board_rows), None)

        display = frame.copy()
        if found:
            cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            cv2.drawChessboardCorners(display, (board_cols, board_rows), corners, found)
            cv2.putText(display, "DETECTED — Press SPACE to capture",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        else:
            cv2.putText(display, "Searching for checkerboard...",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        cv2.putText(display, f"Captured: {len(saved)}/{n_images}",
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        cv2.imshow("ECHO-SAR Camera Calibration", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord(" ") and found:
            img_path = output_dir / f"calib_{len(saved):04d}.png"
            cv2.imwrite(str(img_path), frame)
            saved.append(img_path)
            print(f"  ✅ Captured frame {len(saved)}: {img_path.name}")
            time.sleep(0.3)  # Avoid duplicate captures

    cap.release()
    cv2.destroyAllWindows()
    print(f"\nCapture complete. {len(saved)} frames saved to {output_dir}")
    return saved


def calibrate_from_images(
    image_paths: list[Path],
    board_rows: int,
    board_cols: int,
    square_size_mm: float,
    output_yaml: Path,
) -> Optional[dict]:
    """
    Compute camera calibration from collected checkerboard images.

    Args:
        image_paths: Paths to calibration images.
        board_rows, board_cols: Inner checkerboard corner count.
        square_size_mm: Physical size of each square in mm.
        output_yaml: Where to save the calibration YAML.

    Returns:
        Calibration dict with K, D, image_size, rms_error, or None on failure.
    """
    criteria = cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001

    # Prepare 3D object points: (0,0,0), (1,0,0), ..., (board_cols-1, board_rows-1, 0)
    objp = np.zeros((board_rows * board_cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:board_cols, 0:board_rows].T.reshape(-1, 2)
    objp *= square_size_mm

    objpoints: list[np.ndarray] = []
    imgpoints: list[np.ndarray] = []
    image_size: Optional[tuple] = None
    accepted = 0

    print(f"\n🔍 Processing {len(image_paths)} calibration images...")
    for img_path in image_paths:
        img = cv2.imread(str(img_path))
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if image_size is None:
            image_size = (gray.shape[1], gray.shape[0])  # (W, H)

        found, corners = cv2.findChessboardCorners(gray, (board_cols, board_rows), None)
        if found:
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            objpoints.append(objp)
            imgpoints.append(corners2)
            accepted += 1
            print(f"  ✅ {img_path.name} — corners detected")
        else:
            print(f"  ⚠️  {img_path.name} — checkerboard NOT found, skipping")

    if accepted < 10:
        print(f"\n❌ Only {accepted} usable images (need at least 10). Calibration aborted.")
        return None

    print(f"\n📐 Calibrating with {accepted} images...")
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, image_size, None, None
    )

    # Compute per-image reprojection errors
    per_image_errors = []
    for i, (obj, img_pts) in enumerate(zip(objpoints, imgpoints)):
        proj, _ = cv2.projectPoints(obj, rvecs[i], tvecs[i], K, D)
        err = cv2.norm(img_pts, proj, cv2.NORM_L2) / len(proj)
        per_image_errors.append(float(err))

    calibration = {
        "image_width": int(image_size[0]),
        "image_height": int(image_size[1]),
        "camera_matrix": {
            "rows": 3, "cols": 3,
            "data": K.flatten().tolist(),
        },
        "distortion_coefficients": {
            "rows": 1, "cols": 5,
            "data": D.flatten().tolist(),
        },
        "rms_reprojection_error_px": float(rms),
        "per_image_errors": per_image_errors,
        "board_rows": board_rows,
        "board_cols": board_cols,
        "square_size_mm": square_size_mm,
        "images_used": accepted,
        "calibration_tool": "ECHO-SAR calibrate_camera.py",
    }

    # Save YAML
    output_yaml.parent.mkdir(parents=True, exist_ok=True)
    with open(output_yaml, "w") as f:
        yaml.dump(calibration, f, default_flow_style=False, sort_keys=False)

    # Print summary
    print("\n" + "=" * 54)
    print("  Camera Calibration Results")
    print("=" * 54)
    print(f"  Images used:       {accepted}/{len(image_paths)}")
    print(f"  RMS error:         {rms:.4f} px  ", end="")
    if rms < 0.5:
        print("✅ Excellent")
    elif rms < 1.0:
        print("✅ Acceptable")
    else:
        print("⚠️  Poor — recalibrate with more varied images")
    print(f"\n  Focal length:      fx={K[0,0]:.1f}  fy={K[1,1]:.1f}")
    print(f"  Principal point:   cx={K[0,2]:.1f}  cy={K[1,2]:.1f}")
    print(f"  Distortion k1:     {D[0,0]:.6f}")
    print(f"  Distortion k2:     {D[0,1]:.6f}")
    print(f"\n  Saved to: {output_yaml}")
    print("=" * 54)

    return calibration


def main() -> int:
    parser = argparse.ArgumentParser(
        description="ECHO-SAR camera calibration tool",
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument("--capture", action="store_true",
                        help="Capture frames interactively from live camera")
    parser.add_argument("--images", type=str, default="./calibration_images",
                        help="Directory containing calibration images (default: ./calibration_images)")
    parser.add_argument("--camera-index", type=int, default=0,
                        help="OpenCV camera index (default: 0)")
    parser.add_argument("--rows", type=int, default=DEFAULT_BOARD_ROWS,
                        help=f"Inner checkerboard rows (default: {DEFAULT_BOARD_ROWS})")
    parser.add_argument("--cols", type=int, default=DEFAULT_BOARD_COLS,
                        help=f"Inner checkerboard columns (default: {DEFAULT_BOARD_COLS})")
    parser.add_argument("--square-mm", type=float, default=DEFAULT_SQUARE_SIZE_MM,
                        help=f"Square size in mm (default: {DEFAULT_SQUARE_SIZE_MM})")
    parser.add_argument("--n-images", type=int, default=40,
                        help="Target number of images to capture (default: 40)")
    parser.add_argument("--output", type=str, default="configs/camera_calibration.yaml",
                        help="Output YAML file (default: configs/camera_calibration.yaml)")
    args = parser.parse_args()

    images_dir = Path(args.images)

    # ── Step 1: Capture ───────────────────────────────────────────────
    if args.capture:
        saved = capture_calibration_images(
            output_dir=images_dir,
            board_rows=args.rows,
            board_cols=args.cols,
            n_images=args.n_images,
            camera_index=args.camera_index,
        )
        if len(saved) < 10:
            print("Not enough images captured. Exiting.")
            return 1

    # ── Step 2: Calibrate ─────────────────────────────────────────────
    if not images_dir.exists():
        print(f"❌ Images directory not found: {images_dir}")
        print("   Run with --capture first, or point --images to existing images.")
        return 1

    image_paths = sorted(
        images_dir.glob("*.png")
    ) + sorted(images_dir.glob("*.jpg"))

    if not image_paths:
        print(f"❌ No PNG/JPG images found in {images_dir}")
        return 1

    result = calibrate_from_images(
        image_paths=image_paths,
        board_rows=args.rows,
        board_cols=args.cols,
        square_size_mm=args.square_mm,
        output_yaml=Path(args.output),
    )
    return 0 if result is not None else 1


if __name__ == "__main__":
    sys.exit(main())

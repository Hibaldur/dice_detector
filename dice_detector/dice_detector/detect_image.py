"""Run the detector on image files (no camera / ROS graph needed) - handy for tuning.

  ros2 run dice_detector detect_image die1.png die2.png --out /tmp/dice_out
  ros2 run dice_detector detect_image die.png --set pip_v_min=170 red_s_min=80

Writes <name>_annotated.png and <name>_mask.png (red mask in R, pip mask in G).
Save frames from the live camera with e.g.:
  ros2 run image_view image_saver --ros-args -r image:=/camera/camera/color/image_raw
"""

import argparse
import os
import sys

import cv2

from dice_detector.dice_vision import VisionParams, annotate, debug_masks, detect_die


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("images", nargs="+")
    ap.add_argument("--out", default=".", help="output directory")
    ap.add_argument("--set", nargs="*", default=[], metavar="NAME=VALUE",
                    help="override VisionParams fields")
    args = ap.parse_args(argv if argv is not None else sys.argv[1:])

    overrides = dict(kv.split("=", 1) for kv in args.set)
    params = VisionParams.from_dict({k: float(v) for k, v in overrides.items()})
    os.makedirs(args.out, exist_ok=True)

    for path in args.images:
        img = cv2.imread(path)
        if img is None:
            print(f"{path}: cannot read")
            continue
        det = detect_die(img, params)
        if det is None:
            print(f"{path}: no die")
        else:
            print(f"{path}: value={det.value} conf={det.confidence:.2f} "
                  f"centre=({det.center_px[0]:.1f},{det.center_px[1]:.1f})px "
                  f"pips={len(det.pips)} rejected={len(det.rejected_pips)}")
        stem = os.path.splitext(os.path.basename(path))[0]
        cv2.imwrite(os.path.join(args.out, f"{stem}_annotated.png"), annotate(img, det))
        cv2.imwrite(os.path.join(args.out, f"{stem}_mask.png"), debug_masks(img, params))


if __name__ == "__main__":
    main()

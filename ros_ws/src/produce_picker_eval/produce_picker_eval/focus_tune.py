"""
Interactive live focus tuner for calib_intrinsics.launch.py.

Opens the camera, disables continuous autofocus, and lets a human sweep
focus_absolute by eye while watching a live preview window with a
Laplacian-variance sharpness readout as an objective cross-check -- see
README.md's FOCUS paragraph (§3) for why a fixed, known focus value
matters for calibration validity.

Writes the confirmed value to --out as JSON ({"focus_absolute": N}) so a
calling launch file (calib_intrinsics.launch.py, tune_focus:=true) can
pick it up and feed it straight into calib_capture.py --focus-absolute,
without the operator needing to already know the right number or type it
in by hand.

Standalone tool, not a ROS node -- run directly:
    ros2 run produce_picker_eval focus_tune --device <DEVICE> --out /tmp/focus.json
Requires a display (X11/Wayland forwarding) -- there is no meaningful
headless mode for an interactive-by-eye tool.
"""

import argparse
import json
import pathlib

import cv2

from produce_picker_eval.calib_capture import (
    CalibCaptureError, get_v4l2_control, list_v4l2_controls, open_camera, set_v4l2_control,
)

STEP_FINE = 1
STEP_COARSE = 10


def sharpness_readout(gray):
    """Variance-of-Laplacian over the center half of the frame (no known ROI yet)."""
    h, w = gray.shape[:2]
    roi = gray[h // 4:3 * h // 4, w // 4:3 * w // 4]
    return float(cv2.Laplacian(roi, cv2.CV_64F).var())


def run_tuner(device, cap, initial=None):
    """
    Run the interactive sweep-and-confirm loop.

    Returns the confirmed focus_absolute value, or None if the operator cancelled.
    """
    controls = list_v4l2_controls(device)
    info = controls.get('focus_absolute')
    if info is None:
        raise CalibCaptureError(
            f'{device} has no focus_absolute control -- nothing to tune '
            '(fixed-focus camera? pass tune_focus:=false)')
    lo, hi = info.get('min', 0), info.get('max', 255)

    ok = set_v4l2_control(device, 'focus_automatic_continuous', 0)
    if not ok or get_v4l2_control(device, 'focus_automatic_continuous') != 0:
        raise CalibCaptureError(
            f'could not disable focus_automatic_continuous on {device} -- refusing to tune '
            'manual focus while autofocus might fight it')

    value = initial if initial is not None else get_v4l2_control(device, 'focus_absolute')
    if value is None:
        value = info.get('default', lo)
    value = max(lo, min(hi, value))
    set_v4l2_control(device, 'focus_absolute', value)

    print('=' * 72)
    print('FOCUS TUNER')
    print(f'  focus_absolute range on this camera: {lo}-{hi} (starting at {value})')
    print('  A live preview window should have opened -- click it so it has keyboard focus.')
    print('  Controls:')
    print(f'    + / -   coarse step (+/-{STEP_COARSE})')
    print('    ] / [   fine step (+/-1)')
    print('    ENTER   confirm this value and continue to capture')
    print('    q / ESC cancel (nothing saved, capture will not start)')
    print('  Judge by eye AND by the sharpness number together -- pick the value where')
    print('  both agree it is sharpest at the distance you care about.')
    print('=' * 72)

    confirmed = None
    while True:
        ok_read, frame = cap.read()
        if not ok_read:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        sharp = sharpness_readout(gray)
        vis = frame if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        cv2.putText(
            vis, f'focus_absolute={value} (range {lo}-{hi})  sharpness={sharp:.0f}',
            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.putText(
            vis, 'ENTER=confirm  +/-=coarse  [/]=fine  q=cancel',
            (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        try:
            cv2.imshow('focus_tune', vis)
        except cv2.error as exc:
            raise CalibCaptureError(
                'no display available for focus_tune -- this tool is interactive-only '
                '(needs X11/Wayland forwarding); use tune_focus:=false '
                'focus_absolute:=<value> if you already know a good value') from exc

        key = cv2.waitKey(30) & 0xFF
        new_value = value
        if key in (ord('+'), ord('=')):
            new_value = value + STEP_COARSE
        elif key in (ord('-'), ord('_')):
            new_value = value - STEP_COARSE
        elif key == ord(']'):
            new_value = value + STEP_FINE
        elif key == ord('['):
            new_value = value - STEP_FINE
        elif key in (13, 10):
            confirmed = value
            break
        elif key in (27, ord('q')):
            break

        new_value = max(lo, min(hi, new_value))
        if new_value != value:
            value = new_value
            ok = set_v4l2_control(device, 'focus_absolute', value)
            readback = get_v4l2_control(device, 'focus_absolute')
            if not ok or readback != value:
                print(f'WARNING: focus_absolute={value} did not stick (readback={readback})')

    cv2.destroyAllWindows()
    return confirmed


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--device', required=True,
        help='camera device, e.g. /dev/v4l/by-id/usb-XXXX-video-index0')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--fourcc', default='MJPG')
    parser.add_argument(
        '--initial', type=int, default=None,
        help='starting focus_absolute value (default: whatever the camera currently '
             'reads back)')
    parser.add_argument(
        '--out', type=pathlib.Path, required=True,
        help='where to write the confirmed value as JSON ({"focus_absolute": N})')
    args = parser.parse_args(argv)

    cap = open_camera(args.device, args.width, args.height, args.fourcc)
    print(f'Opened {args.device} at {args.width}x{args.height} {args.fourcc}')
    try:
        confirmed = run_tuner(args.device, cap, initial=args.initial)
    finally:
        cap.release()

    if confirmed is None:
        print('Cancelled -- no focus_absolute value saved, capture will not start.')
        raise SystemExit(1)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({'focus_absolute': confirmed}))
    print(f'Confirmed focus_absolute={confirmed} -> written to {args.out}')
    print('Continuing to capture with this value locked in...')


if __name__ == '__main__':
    main()

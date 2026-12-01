"""Capture and read the tagged Chessbot board from a webcam or image."""
import argparse
from datetime import datetime
import json
from pathlib import Path

import cv2

from .physical import PaperBoardDetector


def save_scan(frame, detection, output):
    result, debug, mask = detection
    output.mkdir(parents=True, exist_ok=True)
    prefix = output / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    for name, image in (('raw', frame), ('debug', debug), ('mask', mask)):
        path = f'{prefix}-{name}.png'
        if not cv2.imwrite(path, image):
            raise OSError(f'Could not save {path}')
    report = prefix.with_suffix('.json')
    report.write_text(json.dumps(result, indent=2) + '\n')
    occupied = [f"{slot['slot']}:{slot['rank']}" for slot in result['capture_slots']
                if slot['state'] == 'occupied']
    print(f"Scan status: {result['status']}")
    print(f"Placement FEN: {result['placement_fen']}")
    print(f"Occupied capture slots: {', '.join(occupied) if occupied else 'none'}")
    for warning in result['warnings']:
        print(warning)
    print(f"Saved {report} and camera images.")


def stable_scan(detector, frames):
    previous = None
    warnings = []
    for frame in frames:
        detection = detector.detect(frame)
        result = detection[0]
        signature = (result['placement_fen'], [s['state'] for s in result['capture_slots']])
        if previous is not None and previous != signature:
            raise ValueError("Board changed between frames. Clear the view and scan again.")
        previous = signature
        warnings.extend(result['warnings'])
    if previous is None:
        raise ValueError("No camera frames received.")
    result['warnings'] = list(dict.fromkeys(warnings))
    result['status'] = 'review' if warnings else 'read'
    return frame, detection


def camera_frames(camera):
    for _ in range(3):
        ok, frame = camera.read()
        if not ok or frame is None:
            raise OSError("Camera stopped delivering frames.")
        yield frame


def run_camera(detector, index, output):
    camera = cv2.VideoCapture(index)
    try:
        if not camera.isOpened():
            raise OSError(f"Could not open camera {index}. Close ffplay and check the device number.")
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        while input('Press Enter to scan the board, or type q to quit. ').strip().lower() != 'q':
            # Drain frames buffered while waiting at the prompt.
            for _ in range(8):
                if not camera.grab():
                    raise OSError("Camera stopped delivering frames.")
            try:
                frame, detection = stable_scan(detector, camera_frames(camera))
                save_scan(frame, detection, output)
            except ValueError as error:
                print(f'No detection: {error}')
    finally:
        camera.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--image', type=Path, help='Scan one saved camera image')
    source.add_argument('--camera', type=int, help='Scan from a webcam, e.g. 0 for /dev/video0')
    parser.add_argument('--output', type=Path, default=Path.home() / 'chessmate-camera-results')
    args = parser.parse_args()
    try:
        detector = PaperBoardDetector()
        if args.image:
            frame = cv2.imread(str(args.image))
            if frame is None:
                raise OSError(f'Could not read {args.image}')
            save_scan(frame, detector.detect(frame), args.output)
        else:
            run_camera(detector, args.camera, args.output)
    except (EOFError, KeyboardInterrupt):
        return
    except (ValueError, OSError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()

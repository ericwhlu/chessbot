"""Replay the three labeled lab photographs, without fitting on their pixels."""
import argparse
from pathlib import Path

import cv2

from chess_vision.physical import PaperBoardDetector


def variants(frame):
    yield 'original', frame
    yield 'quarter turn', cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
    yield 'dim', (frame * .68).astype('uint8')
    yield 'bright', cv2.convertScaleAbs(frame, alpha=.9, beta=30)
    yield 'soft focus', cv2.GaussianBlur(frame, (5, 5), 1.3)
    encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 50])[1]
    yield 'JPEG', cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    yield 'reduced size', cv2.resize(frame, None, fx=.65, fy=.65, interpolation=cv2.INTER_AREA)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('empty', 'pawn', 'lineup'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    detector = PaperBoardDetector()
    for path, expected in ((args.empty, '8/8/8/8/8/8/8/8'),
                           (args.pawn, '8/8/8/8/4P3/8/8/8'),
                           (args.lineup, '8/8/8/8/1KQNPRB1/8/8/8')):
        frame = cv2.imread(str(path))
        if frame is None:
            parser.error(f'Cannot read {path}')
        for name, image in variants(frame):
            result, _, _ = detector.detect(image)
            states = [s['state'] for s in result['capture_slots']]
            if result['placement_fen'] != expected or states.count('free') != 28 or states.count('reserved') != 4:
                raise AssertionError(f"{path.name} ({name}): {result['placement_fen']}, {states}")
            print(path.name, name, result['status'], result['warnings'])


if __name__ == '__main__':
    main()

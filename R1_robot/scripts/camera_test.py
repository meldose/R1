#!/usr/bin/env python3
"""Test a locally accessible camera; R1 camera compatibility is unverified."""
import argparse
import sys


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--device', default='0', help='OpenCV device number or stream URL')
    p.add_argument('--save', help='save one frame to this image path')
    p.add_argument('--show', action='store_true', help='show live preview; press q to stop')
    a = p.parse_args()
    try:
        import cv2
    except ImportError:
        print('Install opencv-python to use this test.', file=sys.stderr)
        return 1
    source = int(a.device) if a.device.isdecimal() else a.device
    cap = cv2.VideoCapture(source)
    try:
        if not cap.isOpened():
            print('Unable to open camera or stream.', file=sys.stderr)
            return 1
        ok, frame = cap.read()
        if not ok or frame is None:
            print('Camera opened but no frame was received.', file=sys.stderr)
            return 1
        print(f'Frame received: {frame.shape[1]}x{frame.shape[0]}')
        if a.save and not cv2.imwrite(a.save, frame):
            print('Could not save frame.', file=sys.stderr)
            return 1
        if a.show:
            while True:
                cv2.imshow('Camera test', frame)
                if cv2.waitKey(1) & 0xff == ord('q'):
                    break
                ok, frame = cap.read()
                if not ok:
                    print('Camera stream ended.', file=sys.stderr)
                    return 1
        return 0
    finally:
        cap.release()
        if a.show:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    sys.exit(main())

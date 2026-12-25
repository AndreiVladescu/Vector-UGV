#!/usr/bin/env python3
"""Measure the camera's field of view with a checkerboard, for cam_hfov_deg (obstacles, yolo_node).

  calibrate_camera.py rtsp://<robot>:8554/yolo     # hold the board in front of the running camera
  calibrate_camera.py photos/*.jpg                 # or from pictures of it

The board: 9x6 inner corners (--corners), printed and glued flat. The square size doesn't matter.
From the stream it takes a view whenever the board has moved enough and is held still, until it has
--views; tilt it both ways, bring it close, and reach every edge of the picture. Prints the
angle across, how far the optical centre is from the middle of the picture, and what the software's
model without lens distortion gets wrong at the edges. Exits non-zero when the fit is poor.
"""
import argparse
import math
import sys

import cv2
import numpy as np


def find(gray, corners):
    """The board's inner corners to a fraction of a pixel, or None."""
    ok, pts = cv2.findChessboardCornersSB(gray, corners, cv2.CALIB_CB_NORMALIZE_IMAGE)
    return pts.reshape(-1, 2).astype(np.float32) if ok else None


def coverage(views, size):
    """Share of an 8x4 grid over the picture that has corners in it."""
    p = np.vstack(views) / size * (8, 4)
    return len({(int(x), int(y)) for x, y in p}) / 32


def calibrate(views, corners, size):
    """views: corner arrays, size: (w, h). Square pixels, two radial terms: enough for this lens,
    and a few dozen views can't bend it into something odd."""
    w, h = size
    board = np.zeros((corners[0] * corners[1], 3), np.float32)
    board[:, :2] = np.mgrid[:corners[0], :corners[1]].T.reshape(-1, 2)
    K = np.array([[w * 0.77, 0, w / 2], [0, w * 0.77, h / 2], [0, 0, 1]])
    flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3
    err, K, dist, _, _ = cv2.calibrateCamera([board] * len(views), [v.reshape(-1, 1, 2) for v in views],
                                             size, K, None, flags=flags)
    f, cx, cy = K[0, 0], K[0, 2], K[1, 2]
    # true ray of points along the picture's edges, and the one a centred pinhole gives them
    edge = np.array([(x, y) for x in np.linspace(0, w, 17) for y in (0, h / 2, h)], np.float64)
    ray = cv2.undistortPoints(edge.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    left, right = ray[(edge[:, 1] == h / 2) & (edge[:, 0] % w == 0)][:, 0]
    hfov = math.atan(right) - math.atan(left)
    model = (edge - (w / 2, h / 2)) / (w / 2) * math.tan(hfov / 2)
    off = np.array([(w / 2 - cx) / f, (h / 2 - cy) / f])  # a tilt of the mount takes this part away
    wrong = np.degrees(np.abs(np.arctan(ray - off) - np.arctan(model))).max()
    return dict(err=err, hfov=math.degrees(hfov), right=-math.degrees(math.atan(off[0])),
                down=-math.degrees(math.atan(off[1])), wrong=wrong, K=K, dist=dist.ravel())


def from_stream(url, corners, want):
    cap = cv2.VideoCapture(url)
    views, size, last = [], None, None
    while len(views) < want:
        ok, img = cap.read()
        if not ok:
            print(f'{url}: no picture', file=sys.stderr)
            break
        size = img.shape[1::-1]
        pts = find(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), corners)
        moved = lambda a: np.abs(pts - a).max()
        # held still (no motion blur), and not a view we have
        if pts is not None and last is not None and moved(last) < size[0] * 0.002 and \
                all(moved(v) > size[0] * 0.05 for v in views):
            views.append(pts)
            print(f'view {len(views)}/{want}, picture covered {coverage(views, size):.0%}', flush=True)
        last = pts
    return views, size


def from_files(files, corners):
    views, size = [], None
    for f in files:
        img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if img is None:
            sys.exit(f'{f}: not a picture')
        if size not in (None, img.shape[::-1]):
            sys.exit(f'{f}: {img.shape[1]}x{img.shape[0]}, the others are {size[0]}x{size[1]}')
        size = img.shape[::-1]
        pts = find(img, corners)
        print(f'{f}: ' + ('board found' if pts is not None else 'no board'))
        if pts is not None:
            views.append(pts)
    return views, size


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('source', nargs='+', help='a stream URL, or pictures')
    ap.add_argument('--corners', default='9x6', help='inner corners of the board')
    ap.add_argument('--views', type=int, default=25)
    args = ap.parse_args()
    corners = tuple(int(v) for v in args.corners.split('x'))
    if '://' in args.source[0]:
        views, size = from_stream(args.source[0], corners, args.views)
    else:
        views, size = from_files(args.source, corners)
    if len(views) < 8:
        sys.exit(f'{len(views)} views of the board, at least 8 needed')
    r, cov = calibrate(views, corners, size), coverage(views, size)
    print(f'{size[0]}x{size[1]}, {len(views)} views, picture covered {cov:.0%}, fit error {r["err"]:.2f} px')
    print(f'cam_hfov_deg: {r["hfov"]:.1f}')
    print(f'optical axis {r["right"]:+.1f} deg right and {r["down"]:+.1f} deg down of the picture\'s middle')
    print(f'worst direction error with that angle and no distortion: {r["wrong"]:.1f} deg')
    if r['err'] > size[0] / 1000 or cov < 0.6:
        sys.exit('poor: more views, held still, out to the corners')


if __name__ == '__main__':
    main()

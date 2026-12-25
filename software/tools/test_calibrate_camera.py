"""Pictures of a board through a known lens: the tool has to find the lens again."""
import math
import subprocess
import sys

import cv2
import numpy as np

W, H, CORNERS = 960, 480, (9, 6)
F = W / 2 / math.tan(math.radians(33))
K = np.array([[F, 0, W / 2 + 9], [0, F, H / 2 - 6], [0, 0, 1]])
DIST = np.array([-0.05, 0.02, 0, 0, 0])


def picture(rvec, tvec, rng):
    """The board (squares of 1) seen from there, by tracing every pixel back to the board."""
    uv = np.stack(np.meshgrid(np.arange(W * 2) / 2, np.arange(H * 2) / 2), -1).reshape(-1, 1, 2)
    ray = np.c_[cv2.undistortPoints(uv, K, DIST).reshape(-1, 2), np.ones(4 * W * H)]
    R = cv2.Rodrigues(np.array(rvec, float))[0]
    o, d = -R.T @ np.array(tvec, float), ray @ R
    xy = o[:2] + d[:, :2] * (-o[2] / d[:, 2])[:, None]
    n = np.floor(xy).astype(int)
    on = (n >= -1).all(1) & (n[:, 0] < CORNERS[0]) & (n[:, 1] < CORNERS[1])
    paper = (xy > -2).all(1) & (xy[:, 0] < CORNERS[0] + 1) & (xy[:, 1] < CORNERS[1] + 1)
    img = np.where(on & (n.sum(1) % 2 == 0), 40, np.where(paper, 220, 110)).reshape(H * 2, W * 2).astype(np.uint8)
    img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA).astype(float)
    return np.clip(img + rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)


def test_finds_the_lens(tmp_path):
    rng = np.random.default_rng(1)
    files = []
    for i, (x, y) in enumerate((x, y) for x in (-7, -2.5, 2.5, 7) for y in (-2.2, 0, 2.2)):
        rvec = (0.45 * (-1) ** i, 0.45 * (-1) ** (i // 2), 0.1 * (i % 3 - 1))
        R = cv2.Rodrigues(np.array(rvec))[0]
        t = np.array([x, y, 17.0]) - R @ (4, 2.5, 0)
        files.append(str(tmp_path / f'{i:02}.png'))
        cv2.imwrite(files[-1], picture(rvec, t, rng))
    tool = __file__.replace('test_', '')
    r = subprocess.run([sys.executable, tool, *files], capture_output=True, text=True)
    print(r.stdout, r.stderr)
    assert r.returncode == 0
    # the true angle across, lens distortion included
    e = cv2.undistortPoints(np.array([[[0, H / 2]], [[W, H / 2]]]), K, DIST)[:, 0, 0]
    true = math.degrees(math.atan(e[1]) - math.atan(e[0]))
    out = r.stdout
    assert abs(float(out.split('cam_hfov_deg: ')[1].split()[0]) - true) < 0.3
    right, down = (float(v) for v in np.array(out.split('optical axis ')[1].split())[[0, 4]])
    assert abs(right - math.degrees(9 / F)) < 0.2 and abs(down + math.degrees(6 / F)) < 0.2


def test_says_no_without_a_board(tmp_path):
    f = str(tmp_path / 'grey.png')
    cv2.imwrite(f, np.full((H, W), 128, np.uint8))
    r = subprocess.run([sys.executable, __file__.replace('test_', ''), f], capture_output=True, text=True)
    assert r.returncode != 0 and '0 views' in r.stderr

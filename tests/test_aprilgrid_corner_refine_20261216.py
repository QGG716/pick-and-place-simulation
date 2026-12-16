"""AprilGrid with small black squares touching the tag corners (field session 2026-12-16):
the corners found must be the image corners, not the detector's ~2 px off ones."""
import cv2
import numpy as np
import pytest

from unloading_sim.workbench.single_carton import tcp_calibration as tc

K = np.array([[407., 0, 422], [0, 407., 244], [0, 0, 1]])


def scene(tilt, squares=True, scale=4, px=2000.):
    """A 5x5 board (80 mm, gap 24 mm, border bits 2, -z front like the field one) seen by the camera."""
    settings = {str(5*r+c): [[c*.104+.08, .496-r*.104, 0], [c*.104, .496-r*.104, 0],
                             [c*.104, .416-r*.104, 0], [c*.104+.08, .416-r*.104, 0]] for r in range(5) for c in range(5)}
    board = tc.Board.from_dict(dict(name='field', dictionary='DICT_APRILTAG_36h11', border_bits=2, source={}, corners=settings))
    m = .06; n = int((.496+2*m)*px); flat = np.full((n, n), 235, np.uint8)
    to = lambda p: (np.asarray(p)[:, :2]+m)*px
    for tag, c in board.corners.items():
        img = board.marker_image(int(tag), 400)
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [400, 0], [400, 400], [0, 400]]), np.float32(to(c)))
        warped = cv2.warpPerspective(img, H, (n, n), flags=cv2.INTER_AREA, borderValue=255)
        mask = cv2.warpPerspective(np.full((400, 400), 255, np.uint8), H, (n, n))
        flat = np.where(mask > 127, warped, flat)
    if squares:
        for i in range(6):
            for j in range(6):
                a = to([[i*.104-.024, j*.104-.024, 0], [i*.104, j*.104, 0]]).round().astype(int)
                flat[a[0, 1]:a[1, 1], a[0, 0]:a[1, 0]] = 20
    R = cv2.Rodrigues(np.radians(np.array(tilt, float)))[0]
    t = np.array([0, 0, .56])-R@np.array([.248, .248, 0])
    G = np.diag([scale, scale, 1.]); G[:2, 2] = (scale-1)/2
    A = np.array([[1/px, 0, -m], [0, 1/px, -m], [0, 0, 1]])
    H = G@K@np.column_stack([R[:, 0], R[:, 1], t])@A
    big = cv2.warpPerspective(flat, H, (848*scale, 480*scale), flags=cv2.INTER_LINEAR, borderValue=200)
    img = cv2.GaussianBlur(cv2.resize(big, (848, 480), interpolation=cv2.INTER_AREA), (0, 0), .8)
    img = np.clip(img+np.random.default_rng(0).normal(0, 2, img.shape), 0, 255).astype(np.uint8)
    truth = {int(k): cv2.projectPoints(np.asarray(c, float), R, t, K, None)[0].reshape(4, 2) for k, c in board.corners.items()}
    return board, cv2.cvtColor(img, cv2.COLOR_GRAY2RGB), truth


@pytest.mark.parametrize('squares', [True, False])
@pytest.mark.parametrize('tilt', [(25, 10, 5), (-30, 15, -8), (5, -35, 12)])
def test_corners_are_the_image_corners(tilt, squares):
    board, rgb, truth = scene(tilt, squares)
    found = tc.detect(rgb, board)
    assert len(found) >= 15
    err = [min(np.linalg.norm(np.roll(q[::d], s, axis=0)-truth[t], axis=1).max() for s in range(4) for d in (1, -1))
           for t, q in found.items()]
    # Without the squares the corner is a blurred single (L) corner: the sub-pixel step itself is biased inwards.
    assert max(err) < (.5 if squares else 1.), (max(err), len(found))


def test_few_tags_keep_the_detector_corners():
    board, rgb, _ = scene((25, 10, 5))
    few = {t: np.zeros((4, 2)) for t in (0, 1, 2)}
    assert tc.refine_on_board(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), few, board) is few

"""El oráculo (TWIN_ORACULO) da las mismas cajas que render_camera + detect_on, sin ruido."""

import numpy as np

from pure_pursuit.twin.camera import CameraModel
from pure_pursuit.twin.oracle import Oracle
from pure_pursuit.twin.params import TwinParams
from pure_pursuit.wro_field import SIGN_MM, randomize
from vision import Vision


def test_oracle_boxes_match_detect_on():
    params = TwinParams()
    cam = CameraModel(params.camera, params)
    field = randomize(1)
    sign = field.signs[0]
    pose = (sign.x, sign.y - SIGN_MM / 2 - 300.0 - params.camera.forward_from_rear_axle_mm, 0.0)
    det = Vision(open_cam=False).detect_on(cam.render_camera(field, *pose))[1]
    got = Oracle(cam, None, noise={}).frame(field, *pose).positions
    n = 0
    for color in ("Red", "Green"):
        for o in got[color]:
            d = min(det[color], key=lambda b: abs(b[0] - o[0]) + abs(b[1] - o[1]), default=None)
            assert d is not None and np.abs(np.array(d) - np.array(o)).max() <= 4
            n += 1
    assert n >= 1

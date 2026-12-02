"""Cono estático a 0.5/1.0/1.5 m de la defensa: lo que la Pi decodifica (distancia, altura, asiento) contra lo real.

uso (cwd src/RASPI/cam): TWIN_LENS_CALIB=pure_pursuit/lens_calib.npz [TWIN_CAM_FISICA=1202] [TWIN_PI_CALIB=vieja|nueva|npz] \
  python -m pure_pursuit.twin.tools.calib.verifica_cam_fisica
Referencia de Erick (52d214f4): lente 21 mm detrás de la defensa; Pi vieja 500/850/1069 mm y altura 89/76/65;
Pi nueva altura 97-106 y asiento ~110 mm."""
import math, sys
import numpy as np
from pure_pursuit import config as C
from pure_pursuit.digital_map import feet_world
from pure_pursuit.surprise import estimate_height
from pure_pursuit.twin.camera import CameraModel
from pure_pursuit.twin.params import TwinParams
from pure_pursuit.wro_field import SIGN_MM, Sign, randomize
from vision import Vision

LENS_BEHIND_BUMPER_MM = 21.0


def main(dists=(500, 1000, 1500), lats=(0.0,)):
    twin = TwinParams()
    cam, bev, _, rep = CameraModel.twin_camera_and_bev(twin)
    print("cam fisica h/tilt/fwd:", round(cam.params.height_mm, 1), round(cam.params.tilt_deg, 2),
          round(cam.params.forward_from_rear_axle_mm, 1), "| Pi C:", C.CAMERA_HEIGHT_MM, C.CAMERA_TILT_DEG,
          C.CAMERA_FWD_MM, "|", (rep or {}).get("fisica"), (rep or {}).get("pi_calib"))
    vision = Vision(open_cam=False)
    vision.min_contour_area = 200.0   # solo geometría: a 1-1.8 m el bloque mide < 1000 px y el runtime lo tiraría (ver SURPRISE_MIN_CONTOUR_AREA)
    vision.RED_REJECT_PINK = bool(getattr(C, "VISION_RED_REJECT_PINK", False))
    field = randomize(1)
    xr, yr = -1100.0, -1400.0   # carril libre, mirando al norte
    lens_y = yr + cam.params.forward_from_rear_axle_mm
    for lat in lats:
        for d in dists:
            near = lens_y + LENS_BEHIND_BUMPER_MM + d
            sy = near + SIGN_MM / 2.0
            field.signs = [Sign(xr + lat, sy, "Red", "N", "T1")]
            _, pos = vision.detect_on(cam.render_camera(field, xr, yr, 0.0))
            objs = pos.get("Red", [])
            if not objs:
                print(f"d={d} lat={lat:+.0f}: sin detección"); continue
            obj = max(objs, key=lambda o: o[2] * o[3])
            z = estimate_height(bev, obj, (cam.params.height, cam.params.width))
            # H directa, sin el recorte al BEV de 400 px (a 1+ m el pie cae fuera; la Pi usa el cuadro ancho)
            f = np.asarray(bev.H) @ np.array([obj[0] + obj[2] / 2.0, obj[1] + obj[3] - 1.0, 1.0])
            m = (f[0] / f[2], f[1] / f[2])
            wx, wy = feet_world([(m[0], m[1], "Red")], (xr, yr), 0.0)[0][:2]
            foot = (C.ROBOT_BEV_Y - m[1]) * C.MM_PER_PX + C.BEV_ORIGIN_AHEAD_OF_REAR_AXLE_MM   # pie desde eje trasero
            true_foot = near - yr
            seat = math.hypot(wx - (xr + lat), wy - sy)
            print(f"d={d:4d} lat={lat:+4.0f}: dist pie {foot - true_foot + d:7.0f} (verdad {d}) altura "
                  f"{z if z is None else round(z)} asiento fuera {seat:5.0f} mm (dy {wy - sy:+.0f} dx {wx - xr - lat:+.0f})")


if __name__ == "__main__":
    main()

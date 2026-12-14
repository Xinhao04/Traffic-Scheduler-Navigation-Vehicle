# ECE 5725 | USB camera
import cv2
from config import CAMERA_INDEX


def frames():
    camera = cv2.VideoCapture(CAMERA_INDEX)
    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError("Cannot read the USB camera.")
            yield frame
    finally:
        camera.release()

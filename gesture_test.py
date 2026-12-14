# ECE 5725 | Hand segmentation and gesture classification
import time
from http.server import BaseHTTPRequestHandler

import cv2


class Preview(BaseHTTPRequestHandler):
    image = None

    def do_GET(self):
        if self.path != "/":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        previous = None
        try:
            while True:
                image = Preview.image
                if image is not None and image is not previous:
                    header = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(image)}\r\n\r\n"
                    self.wfile.write(header.encode() + image + b"\r\n")
                    previous = image
                time.sleep(0.05)
        except (ConnectionError, TimeoutError):
            pass


def hand_image(frame):
    frame = cv2.resize(frame, (320, 240))
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray[20:220, 35:285], (7, 7), 0)


def hand_mask(frame, background, bright_hand=None):
    # On a dark backdrop we can isolate the hand by brightness alone.
    gray = hand_image(frame)
    if bright_hand is None:
        gray = cv2.absdiff(gray, background)
        threshold, kernel = 22, 5
    else:
        threshold, kernel = bright_hand, 3
    _, mask = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY)
    return cv2.medianBlur(mask, kernel)


def classify_hand(frame, background, bright_hand=None):
    mask = hand_mask(frame, background, bright_hand)
    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    if not contours:
        return "idle"

    hand = max(contours, key=cv2.contourArea)
    if not 1800 < cv2.contourArea(hand) < 20000:
        return "idle"

    x, y, width, height = cv2.boundingRect(hand)
    if x < 3 or y < 3 or x + width > mask.shape[1] - 3:
        return "idle"

    hull = cv2.convexHull(hand, returnPoints=False)
    if len(hull) < 4:
        return "idle"
    try:
        gaps = cv2.convexityDefects(hand, hull)
    except cv2.error:
        return "idle"

    # Keep deep, narrow gaps between fingers. Skip gaps near the wrist.
    finger_gaps = 0
    for start, end, near, depth in ([] if gaps is None else gaps[:, 0]):
        if depth / 256 < max(7, height * 0.1):
            continue
        point = hand[near, 0]
        if point[1] > y + 0.65 * height:
            continue
        a = hand[start, 0] - point
        b = hand[end, 0] - point
        if a @ b > -0.17 * cv2.norm(a) * cv2.norm(b):
            finger_gaps += 1

    if finger_gaps >= 2:
        return "palm"

    hull_area = cv2.contourArea(cv2.convexHull(hand))
    solidity = cv2.contourArea(hand) / hull_area
    if finger_gaps == 1 and height > 1.25 * width and solidity < 0.86:
        return "peace"
    if finger_gaps == 0 and 0.75 < height / width < 1.35 and solidity > 0.90:
        return "fist"
    return "idle"

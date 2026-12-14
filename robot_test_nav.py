# ECE 5725 | Camera worker and navigation loop
from config import STOP_PIN
import os
import time
from collections import deque
from contextlib import closing
from http.server import ThreadingHTTPServer
from threading import Event, Thread

from wheel_control_nav import run_route


def run_vision(args, stop, publish):
    allowed_markers = {2, 5, 6}
    if args.route:
        allowed_markers = {leg[1] for leg in args.route}
        allowed_markers.update((2, args.planned_start[1]))
    os.environ["SDL_VIDEODRIVER"] = "dummy"
    import pygame
    import cv2
    import faces
    import gesture_test as gesture
    from camera import frames
    from markers import find_markers, make_detector

    detector = make_detector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    recent = deque(maxlen=7)
    recent_markers = deque(maxlen=3)
    marks, marker = [], None
    next_detection = 0.0

    def detect_marker(frame):
        marks = find_markers(frame, detector)
        eligible = [(marker, points) for marker, _, points in marks
                    if marker in allowed_markers]
        best = max(eligible, key=lambda item: cv2.contourArea(item[1]), default=None)
        recent_markers.append(best[0] if best else None)
        marker = recent_markers[-1]
        # Three matching detections keep a passing card from starting a leg.
        confirmed = recent_markers.count(marker) == recent_markers.maxlen
        return marks, marker if confirmed else None

    moods = {"idle": "idle", "palm": "surprised", "fist": "focused", "peace": "happy"}
    visible = "idle"
    last_face = None
    hold = 0
    last_log = 0
    background = None
    if args.preview:
        gesture.Preview.image = None
        server = ThreadingHTTPServer(("127.0.0.1", 8765), gesture.Preview)
        Thread(target=server.serve_forever, daemon=True).start()

    try:
        pygame.display.init()
        pygame.font.init()
        font = pygame.font.Font(None, 25)
        screen = pygame.Surface((320, 240))
        display = faces.pitft_output(screen)
        print("Keep camera view empty for 3 seconds.", flush=True)
        with display as show, closing(frames()) as images:
            if show:
                faces.draw_face(screen, "focused" if args.key_status else "idle")
                if args.key_status:
                    screen.blit(font.render(args.key_status, True, "white", "black"), (10, 212))
                show()
            warmup = time.monotonic() + 3
            for frame in images:
                captured = time.monotonic()
                if stop.is_set():
                    break
                if background is None:
                    if captured < warmup:
                        continue
                    background = gesture.hand_image(frame)
                    print("Vision ready.", flush=True)
                red = faces.sees_red_target(frame)
                if captured >= next_detection:
                    marks, marker = detect_marker(frame)
                    next_detection = captured + 0.3
                hand = gesture.classify_hand(frame, background, args.bright_hand)
                recent.append(hand)
                candidate = max(moods, key=recent.count)
                confirmed = recent.count(candidate) >= 4
                if confirmed:
                    if candidate == visible and visible != "idle":
                        hold = captured + 1.2
                    elif captured >= hold:
                        visible = candidate
                        hold = captured + 1.2 if visible != "idle" else 0
                # Motion uses confirmed frame votes, independent of the face hold time.
                motion_hand = candidate if confirmed else None
                publish(captured, red, motion_hand, marker)
                face = "happy" if red else moods[visible]
                status = args.key_status
                if status.startswith("LOCKED"):
                    face = "focused"
                elif status == "UNLOCKED" and visible == "idle" and not red:
                    face = "happy"
                if show and (face, status) != last_face:
                    faces.draw_face(screen, face)
                    if status:
                        screen.blit(font.render(status, True, "white", "black"), (10, 212))
                    show()
                    last_face = (face, status)
                summary = ", ".join(f"ID {marker}: {offset:+.0f}px"
                                    for marker, offset, _ in marks) or "No marker"
                label = f"{visible}, red={red} | {summary}"
                if captured - last_log >= 0.5:
                    print(label, flush=True)
                    last_log = captured
                if args.preview:
                    view = cv2.resize(frame, (320, 240))
                    height, width = frame.shape[:2]
                    for _, _, points in marks:
                        scaled = points * (320 / width, 240 / height)
                        cv2.polylines(view, [scaled.astype("int32")], True, (255, 200, 0), 2)
                    # Match the crop in gesture_test.hand_image.
                    cv2.rectangle(view, (35, 20), (284, 219), (0, 255, 0), 2)
                    mask = gesture.hand_mask(frame, background, args.bright_hand)
                    mask = cv2.copyMakeBorder(mask, 20, 20, 35, 35,
                                              cv2.BORDER_CONSTANT, value=0)
                    view = cv2.hconcat([view, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)])
                    view = cv2.copyMakeBorder(view, 0, 24, 0, 0,
                                              cv2.BORDER_CONSTANT, value=0)
                    cv2.putText(view, f"Raw: {hand} | Confirmed: {label}", (8, 257),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
                    ok, jpg = cv2.imencode(".jpg", view)
                    if ok:
                        gesture.Preview.image = jpg.tobytes()
    finally:
        pygame.quit()
        if args.preview:
            server.shutdown()
            server.server_close()


def run_navigation(plan, start, args):
    args.route = plan
    args.planned_start = start
    args.key_status = "LOCKED"

    stop = Event()
    latest = (0.0, False, None, None)
    failure = []

    def publish(timestamp, red, hand, marker):
        nonlocal latest
        latest = timestamp, red, hand, marker

    def vision_worker():
        try:
            run_vision(args, stop, publish)
        except Exception as exc:
            failure.append(exc)

    thread = Thread(target=vision_worker, daemon=True)
    try:
        thread.start()
        deadline = time.monotonic() + 15
        import RPi.GPIO as gpio

        gpio.setmode(gpio.BCM)
        gpio.setup(STOP_PIN, gpio.IN, pull_up_down=gpio.PUD_UP)
        try:
            while latest[0] == 0 and thread.is_alive() and time.monotonic() < deadline:
                if gpio.input(STOP_PIN) == gpio.LOW:
                    print("Stopped: quit button.", flush=True)
                    return
                stop.wait(0.02)
            if gpio.input(STOP_PIN) == gpio.LOW:
                print("Stopped: quit button.", flush=True)
                return
        finally:
            gpio.cleanup(STOP_PIN)
        if failure:
            raise failure[0]
        if latest[0] == 0:
            raise RuntimeError("No camera frames after warm-up.")
        run_route(args, lambda: (0.0, False, None, None) if failure else latest)
        if failure:
            raise failure[0]
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
    finally:
        stop.set()
        if thread.ident is not None:
            thread.join(timeout=2)

# ECE 5725 | Touch controls and traffic-aware A* routing
"""PiTFT route selection and time-based routing for the printed 3x3 map."""
import argparse
import json
from pathlib import Path
from heapq import heappop, heappush
from config import PIVOT_SECONDS, PIVOT_DUTY
from config import BRIGHT_HAND, PLANNING_SPEED, STOP_PIN, TOUCH_DEVICE, TURN_COST_SECONDS

from map_planner import DIRECTIONS, HEADINGS, MARKERS, POSITIONS, ROADS, TURN_COUNT, road_graph, route_steps

# Intersection centers measured on the supplied map image, in pixels.
COLUMNS = (239, 942, 1973)
ROWS = (389, 1045, 1936)
METERS_PER_PIXEL = 0.50 / (COLUMNS[1] - COLUMNS[0])
LEVEL_NAMES = ("None", "Low", "Medium", "High")
TIME_FACTORS = (1.0, 1.5, 2.0, 2.5)
LEVEL_COLORS = ("#263248", "#25634d", "#8a590e", "#a0343f")


def road_lengths():
    lengths = {}
    for a, b in ROADS:
        row_a, col_a = POSITIONS[a]
        row_b, col_b = POSITIONS[b]
        pixels = abs(ROWS[row_a] - ROWS[row_b]) + abs(COLUMNS[col_a] - COLUMNS[col_b])
        lengths[a + b] = pixels * METERS_PER_PIXEL
    return lengths


def fastest_route(start, goal, congestion, speed, turn_seconds, lengths):
    """A* over intersection and heading, with an admissible travel-time bound."""
    neighbors = road_graph(lengths)
    goal_row, goal_col = POSITIONS[goal]
    min_time = min(lengths.values()) / speed

    def estimate(node):
        row, col = POSITIONS[node]
        return (abs(row - goal_row) + abs(col - goal_col)) * min_time

    # We start facing south. Arriving from another direction changes the next turn cost.
    best = {(start, "S"): 0.0}
    queue = [(estimate(start), 0.0, (start,), "S")]
    while queue:
        _, elapsed, path, heading = heappop(queue)
        node = path[-1]
        if elapsed > best[node, heading]:
            continue
        if node == goal:
            return path, elapsed
        row, col = POSITIONS[node]
        for neighbor, distance in neighbors[node]:
            next_row, next_col = POSITIONS[neighbor]
            direction = DIRECTIONS[next_row - row, next_col - col]
            delta = (HEADINGS.index(direction) - HEADINGS.index(heading)) % 4
            traffic = TIME_FACTORS[congestion[neighbor]]
            drive_time = distance / speed * traffic
            turn_time = min(delta, 4 - delta) * turn_seconds
            arrival = elapsed + drive_time + turn_time
            key = neighbor, direction
            if arrival < best.get(key, float("inf")):
                best[key] = arrival
                heappush(queue, (arrival + estimate(neighbor), arrival, path + (neighbor,), direction))
    raise RuntimeError("No route found.")


def touch_position(device, axes, position):
    coords = []
    for axis in axes:
        info = device.absinfo(axis)
        value = position.get(axis, info.value)
        coords.append(max(0.0, min(1.0, (value - info.min) / (info.max - info.min))))
    x, y = coords
    return (round(319 * x), round(239 * y))


CALIBRATION_TARGETS = ((32, 30), (287, 30), (32, 209))


def calibrated_point(point, samples):
    (x0, y0), (x1, y1), (x2, y2) = samples
    dx, dy = point[0] - x0, point[1] - y0
    ax, ay, bx, by = x1 - x0, y1 - y0, x2 - x0, y2 - y0
    det = ax * by - ay * bx
    if abs(det) < 100:
        raise ValueError("Touch samples are too close. Check input device and try again.")
    horizontal = (dx * by - dy * bx) / det
    vertical = (ax * dy - ay * dx) / det
    return round(32 + horizontal * 255), round(30 + vertical * 179)


def select_route(args, quit_pressed):
    import os
    from select import select
    from evdev import InputDevice, ecodes
    os.environ["SDL_VIDEODRIVER"] = "dummy"
    import pygame
    import faces

    start, goal, mode = "A", "I", "Traffic"
    traffic = dict.fromkeys(POSITIONS, 0)
    lengths = road_lengths()
    device = InputDevice(args.touch_device)
    capabilities = device.capabilities()
    single_touch = ecodes.BTN_TOUCH in capabilities.get(ecodes.EV_KEY, ())
    axes = (ecodes.ABS_X, ecodes.ABS_Y)
    if not all(axis in capabilities.get(ecodes.EV_ABS, ()) for axis in axes):
        axes = (ecodes.ABS_MT_POSITION_X, ecodes.ABS_MT_POSITION_Y)
    print(f"Touch input: {device.name} ({device.path}), axes {axes}", flush=True)
    pygame.font.init()
    screen = pygame.Surface((320, 240))
    font = pygame.font.Font(None, 19)
    small = pygame.font.Font(None, 15)
    tabs = {name: pygame.Rect(6 + i * 104, 24, 99, 27)
            for i, name in enumerate(("Start point", "Destination", "Traffic"))}
    nodes = {node: pygame.Rect(6 + col * 104, 56 + row * 38, 99, 34)
             for node, (row, col) in POSITIONS.items()}
    go = pygame.Rect(6, 207, 151, 29)
    quit_button = pygame.Rect(163, 207, 151, 29)
    position = {}
    released = False

    def label(value, x, y, face=font):
        screen.blit(face.render(value, True, "#ffffff"), (x, y))

    def button(rect, value, color):
        pygame.draw.rect(screen, color, rect, border_radius=4)
        label(value, rect.x + 6, rect.y + 7)

    def read_touch():
        nonlocal released
        point = None
        while point is None:
            if quit_pressed():
                raise KeyboardInterrupt
            ready, _, _ = select([device], [], [], 0.05)
            if not ready:
                continue
            for event in device.read():
                if event.type == ecodes.EV_ABS:
                    position[event.code] = event.value
                    if (not single_touch and event.code == ecodes.ABS_MT_TRACKING_ID
                            and event.value == -1):
                        released = True
                elif event.type == ecodes.EV_KEY and event.code == ecodes.BTN_TOUCH:
                    released = event.value == 0
                elif event.type == ecodes.EV_SYN and released:
                    point = touch_position(device, axes, position)
                    point = point[0], screen.get_height() - 1 - point[1]
                    released = False
                    print(f"Touch at {point}", flush=True)
        return point

    calibration_file = Path(__file__).with_name(".nav_touch_calibration.json")
    calibration_key = [device.name, list(axes), 0]
    samples = None
    try:
        with faces.pitft_output(screen, rotate_180=True) as show:
            if calibration_file.exists() and not args.calibrate_touch:
                saved = json.loads(calibration_file.read_text(encoding="utf-8"))
                if saved["device"] == calibration_key:
                    samples = saved["samples"]
            if args.calibrate_touch:
                samples = []
                for index, target in enumerate(CALIBRATION_TARGETS, 1):
                    screen.fill("#111827")
                    label(f"Tap the center of the cross ({index}/3)", 30, 116)
                    x, y = target
                    # Keep the calibration targets at their original physical positions.
                    x = screen.get_width() - 1 - x
                    y = screen.get_height() - 1 - y
                    pygame.draw.line(screen, "white", (x - 10, y), (x + 10, y), 2)
                    pygame.draw.line(screen, "white", (x, y - 10), (x, y + 10), 2)
                    show()
                    samples.append(read_touch())
                try:
                    calibrated_point(samples[0], samples)
                except ValueError as exc:
                    raise SystemExit(str(exc)) from exc
                calibration_file.write_text(json.dumps({"device": calibration_key, "samples": samples}),
                                            encoding="utf-8")
            while True:
                path, eta = fastest_route(start, goal, traffic, PLANNING_SPEED, TURN_COST_SECONDS, lengths)
                screen.fill("#111827")
                label(f"From {start} to {goal}   Facing south", 7, 5)
                for name, rect in tabs.items():
                    button(rect, name, "#285c99" if name == mode else "#263248")
                for node, rect in nodes.items():
                    button(rect, f"{node}  {LEVEL_NAMES[traffic[node]]}", LEVEL_COLORS[traffic[node]])
                label("Traffic: tap a node to cycle levels", 7, 174, small)
                label(f"{'-'.join(path)}   ETA {eta:.1f} s", 7, 190, small)
                button(go, "Start", "#25634d" if start != goal else "#263248")
                button(quit_button, "Exit", "#632e39")
                show()
                point = read_touch()
                if samples:
                    point = calibrated_point(point, samples)
                x, y = point
                point = screen.get_width() - 1 - x, screen.get_height() - 1 - y
                print(f"Mapped touch: {point}", flush=True)
                if quit_button.collidepoint(point):
                    return None
                if go.collidepoint(point) and start != goal:
                    return start, path, eta, lengths
                for name, rect in tabs.items():
                    if rect.collidepoint(point):
                        mode = name
                for node, rect in nodes.items():
                    if rect.inflate(4, 4).collidepoint(point):
                        if mode == "Start point":
                            start = node
                        elif mode == "Destination":
                            goal = node
                        else:
                            traffic[node] = (traffic[node] + 1) % len(LEVEL_NAMES)
    finally:
        device.close()
        pygame.font.quit()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--touch-device", default=TOUCH_DEVICE)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--bright-hand", type=int, default=BRIGHT_HAND)
    parser.add_argument("--calibrate-touch", action="store_true", help="Calibrate touch using three screen points")
    parser.add_argument("--pivot-seconds", type=float, default=PIVOT_SECONDS)
    parser.add_argument("--pivot-duty", type=float, default=PIVOT_DUTY)
    args = parser.parse_args()
    if not 0 < args.pivot_seconds <= 5:
        parser.error("--pivot-seconds must be in (0, 5].")
    if not 0.30 <= args.pivot_duty <= 0.88:
        parser.error("--pivot-duty must be between 0.30 and 0.88.")
    import RPi.GPIO as gpio

    gpio.setmode(gpio.BCM)
    gpio.setup(STOP_PIN, gpio.IN, pull_up_down=gpio.PUD_UP)
    try:
        result = select_route(args, lambda: gpio.input(STOP_PIN) == gpio.LOW)
    except KeyboardInterrupt:
        print("Stopped.", flush=True)
        return
    finally:
        gpio.cleanup(STOP_PIN)
    if result is None:
        return
    start, path, eta, lengths = result
    print(f"Fastest route: {' -> '.join(path)}, estimated {eta:.1f}s", flush=True)
    plan = [(node, marker, length, TURN_COUNT[turn])
            for _, node, turn, length, marker in route_steps(path, "S", lengths)]
    from robot_test_nav import run_navigation
    run_navigation(plan, (start, MARKERS[start]), args)


if __name__ == "__main__":
    main()

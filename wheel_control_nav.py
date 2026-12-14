# ECE 5725 | Encoder feedback, wheel speed and route execution
import time
from collections import deque
from threading import Lock
import config as cfg


def make_wheels(gpio):
    # The motors face opposite ways on the chassis.
    for pins, inverted, base in zip((cfg.LEFT_PINS, cfg.RIGHT_PINS), (True, False), cfg.BASE_DUTIES):
        yield Wheel(gpio, pins, inverted, cfg.PULSES_PER_TURN, base)


def limit(value, low, high):
    return max(low, min(high, value))


class Encoder:
    def __init__(self, gpio, pin, pulses_per_turn):
        self.gpio, self.encoder = gpio, pin
        self.count, self.lock = 0, Lock()
        self.pulses_per_turn = pulses_per_turn
        self.samples = deque(maxlen=5)
        self.watch_encoder()

    def watch_encoder(self):
        self.gpio.setup(self.encoder, self.gpio.IN)
        self.gpio.add_event_detect(self.encoder, self.gpio.RISING,
                                   callback=self.count_pulse)

    # The GPIO callback only counts edges. The control loop computes RPM.
    def count_pulse(self, _channel):
        with self.lock:
            self.count += 1

    def read_count(self):
        with self.lock:
            return self.count

    def sample(self, now):
        count = self.read_count()
        self.samples.append((now, count))
        start, old_count = self.samples[0]
        elapsed = now - start
        rpm = (count - old_count) * 60 / (self.pulses_per_turn * elapsed) if elapsed else 0.0
        return rpm, count

class Wheel:
    def __init__(self, gpio, pins, inverted, pulses_per_turn, base_duty):
        pwm_pin, first, second, encoder = pins
        self.encoder = Encoder(gpio, encoder, pulses_per_turn)
        self.gpio = gpio
        self.direction_pins = (first, second)
        self.inverted = inverted
        self.base_duty = base_duty
        self.integral = 0.0
        gpio.setup(pwm_pin, gpio.OUT, initial=gpio.LOW)
        gpio.setup(first, gpio.OUT, initial=int(not inverted))
        gpio.setup(second, gpio.OUT, initial=int(inverted))
        self.pwm = gpio.PWM(pwm_pin, cfg.PWM_HZ)
        self.pwm.start(0)

    def close(self):
        pwm, self.pwm = self.pwm, None
        pwm.stop()

    def stop_motion(self):
        self.pwm.ChangeDutyCycle(0)
        self.integral = 0.0
        self.encoder.samples.clear()

    def set_direction(self, direction):
        self.stop_motion()
        forward = (direction > 0) != self.inverted
        first, second = self.direction_pins
        self.gpio.output(first, int(forward))
        self.gpio.output(second, int(not forward))

    def drive(self, rpm, dt, trim=0.0, min_duty=0.30):
        error = cfg.TARGET_RPM - rpm if len(self.encoder.samples) >= 5 else 0.0
        base = (self.base_duty + trim) * cfg.TARGET_RPM / cfg.CALIBRATION_RPM
        candidate = self.integral + cfg.KI * error * dt
        trial = base + cfg.KP * error + candidate
        # At a PWM limit, integrate only when the error brings duty back in range.
        in_range = min_duty <= trial <= cfg.MAX_DUTY
        above_limit = trial > cfg.MAX_DUTY and error < 0
        below_limit = trial < min_duty and error > 0
        if in_range or above_limit or below_limit:
            self.integral = candidate
        duty = limit(base + cfg.KP * error + self.integral, min_duty, cfg.MAX_DUTY)
        self.pwm.ChangeDutyCycle(duty * 100)
        return duty


def run_route(args, vision_state):
    import math
    import RPi.GPIO as gpio

    gpio.setmode(gpio.BCM)
    wheels = []
    try:
        gpio.setup(cfg.STOP_PIN, gpio.IN, pull_up_down=gpio.PUD_UP)
        wheels.extend(make_wheels(gpio))

        per_meter = cfg.PULSES_PER_TURN / (math.pi * cfg.WHEEL_DIAMETER)
        next_tick = settle_until = time.monotonic()
        remaining = []
        route = args.route
        route_index = 0
        marker_confirmed = False
        turn_pulses = math.radians(90) * cfg.TRACK_WIDTH / 2 * per_meter
        goals = None
        paused = False
        timed_turn = None
        turn_started = None
        previous_hand = None
        last_counts = [wheel.encoder.read_count() for wheel in wheels]
        last_pulse = [next_tick, next_tick]

        start_name, start_id = args.planned_start
        print(f"Waiting for start {start_name} (ID {start_id}).", flush=True)
        if not wait_for_card(start_id, False, gpio, vision_state):
            return
        args.key_status = "UNLOCKED"
        print(args.key_status, flush=True)
        print(f"Start confirmed: {start_name} (ID {start_id}).", flush=True)

        while True:
            now = time.monotonic()
            stamp, red, hand, marker = vision_state()
            if gpio.input(cfg.STOP_PIN) == gpio.LOW:
                print("Stopped: quit button.", flush=True)
                break
            if now - stamp > 0.75:
                print("Stopped: camera frames stopped.", flush=True)
                break

            palm_edge = hand == "palm" and previous_hand != "palm"
            previous_hand = hand
            # Navigation pauses on a fist. The separate demo also stops for red.
            blocked = hand == "fist"
            if blocked and (goals is not None or remaining):
                if not paused:
                    if turn_started is not None:
                        timed_turn = max(0.0, timed_turn - (now - turn_started))
                        turn_started = None
                    for wheel in wheels:
                        wheel.stop_motion()
                    print("Paused: fist.", flush=True)
                paused = True
            elif paused and palm_edge and not blocked:
                paused = False
                settle_until = now + 0.25
                last_pulse = [settle_until, settle_until]
                print("Resumed.", flush=True)

            target_name, target_id, distance, turns = route[route_index]
            source_name, source_id = args.planned_start if route_index == 0 else route[route_index - 1][:2]
            if goals is None and not remaining and not blocked and not paused:
                marker_confirmed = False
                # A and B are wired in the opposite order to the front view.
                direction = (1, -1) if turns < 0 else (-1, 1)
                for _ in range(abs(turns)):
                    remaining.append((direction, turn_pulses))
                remaining.append(((1, 1), distance * per_meter))
                print(f"Heading to {target_name} (ID {target_id}), {distance:g} m.", flush=True)
            elif goals is not None and phase == "straight" and marker == target_id:
                # Ignore a confirmed marker cached before this road segment started.
                marker_confirmed |= stamp >= phase_started

            if paused or now < settle_until:
                next_tick = now
                time.sleep(0.01)
                continue

            if goals is None and remaining:
                directions, pulses = remaining.pop(0)
                phase = "straight" if directions == (1, 1) else "pivot"
                duties = [0.0, 0.0]
                counts_at_goal = [None, None]
                waiting_for_marker = False
                last_counts = [wheel.encoder.read_count() for wheel in wheels]
                start_counts = last_counts.copy()
                phase_started = now
                goals = [count + max(1, round(pulses)) for count in start_counts]
                # Route turns use a timer. Straight legs still use encoder distance.
                timed_turn = args.pivot_seconds if phase == "pivot" else None
                turn_started = None
                if timed_turn is None:
                    print(f"ID {target_id}: starting {phase}, A/B direction {directions}, "
                          f"target {goals[0] - start_counts[0]} pulses per wheel.", flush=True)
                else:
                    print(f"ID {target_id}: starting timed pivot, {timed_turn:.2f}s "
                          f"at PWM {args.pivot_duty:.0%}.", flush=True)
                for wheel, direction in zip(wheels, directions):
                    wheel.set_direction(direction)
                last_pulse = [now, now]

            if goals is not None and timed_turn is not None:
                if timed_turn == 0 or (turn_started is not None and now - turn_started >= timed_turn):
                    for wheel in wheels:
                        wheel.stop_motion()
                    goals = timed_turn = turn_started = None
                    settle_until = now + 0.25
                    print("Timed pivot complete.", flush=True)
                elif turn_started is None:
                    for wheel in wheels:
                        wheel.pwm.ChangeDutyCycle(args.pivot_duty * 100)
                    turn_started = time.monotonic()
                time.sleep(0.01)
                continue

            if goals is not None:
                counts = [wheel.encoder.read_count() for wheel in wheels]
                done = [count >= goal for count, goal in zip(counts, goals)]
                for i, finished in enumerate(done):
                    if finished and counts_at_goal[i] is None:
                        counts_at_goal[i] = counts[i]
                        print(f"ID {target_id} {phase}: {'AB'[i]} reached goal at "
                              f"{counts[i] - start_counts[i]}/{goals[i] - start_counts[i]} pulses "
                              f"after {now - phase_started:.2f}s, PWM before stop {duties[i]:.0%}.",
                              flush=True)
                if all(done):
                    if not waiting_for_marker:
                        for wheel in wheels:
                            wheel.stop_motion()
                    if not marker_confirmed:
                        if not waiting_for_marker:
                            print(f"At distance limit. Waiting for {target_name} (ID {target_id}).", flush=True)
                            waiting_for_marker = True
                            retry_clear_since = None
                            retry_ready = False
                            print(f"For a retry, return to {source_name} and show ID {source_id} "
                                  "after clearing the camera.", flush=True)
                        if marker is None:
                            if retry_clear_since is None:
                                retry_clear_since = stamp
                            elif stamp - retry_clear_since >= 0.5:
                                retry_ready = True
                        else:
                            retry_clear_since = None
                            if retry_ready and marker == source_id and not blocked:
                                goals = None
                                remaining.clear()
                                settle_until = now + 0.25
                                print(f"Restarting {source_name} -> {target_name}.", flush=True)
                        time.sleep(0.01)
                        continue
                    goals = None
                    settle_until = now + 0.25
                    print(f"Arrived at {target_name} (ID {target_id}).", flush=True)
                    route_index += 1
                    if route_index == len(route):
                        args.key_status = "LOCKED"
                        print("Route complete. LOCKED.", flush=True)
                        return
                else:
                    retry_segment = False
                    for i, (wheel, count) in enumerate(zip(wheels, counts)):
                        if done[i]:
                            if duties[i]:
                                wheel.stop_motion()
                                duties[i] = 0.0
                        elif count != last_counts[i]:
                            last_pulse[i] = now
                        elif now - last_pulse[i] >= cfg.NO_PULSE_TIMEOUT:
                            for motor in wheels:
                                motor.stop_motion()
                            stalled = [
                                f"{name} (encoder BCM {wheel.encoder.encoder})"
                                for name, wheel, finished, count, previous, last in
                                zip("AB", wheels, done, counts, last_counts, last_pulse)
                                if not finished and count == previous and now - last >= cfg.NO_PULSE_TIMEOUT
                            ]
                            print("Encoder timeout channels: " + ", ".join(stalled), flush=True)
                            side = ("left", "right")[i]
                            print(f"Stopped: no encoder pulses on {side}. ID {target_id}, phase={phase}.",
                                  flush=True)
                            for name, current, start, goal, duty in zip("AB", counts, start_counts, goals, duties):
                                print(f"  {name}: {current - start}/{goal - start} pulses, "
                                      f"last PWM {duty:.0%}", flush=True)
                            for name, current, at_goal in zip("AB", counts, counts_at_goal):
                                if at_goal is not None:
                                    print(f"  {name}: +{current - at_goal} pulses after reaching goal.",
                                          flush=True)
                            previous_status = args.key_status
                            args.key_status = f"STOPPED - retry ID {source_id}"
                            print(f"Return to {source_name}, clear the camera, then show ID {source_id} "
                                  f"to restart {source_name} -> {target_name}.", flush=True)
                            if not wait_for_card(source_id, True, gpio, vision_state):
                                return
                            args.key_status = previous_status
                            goals = None
                            remaining.clear()
                            settle_until = time.monotonic() + 0.25
                            print(f"Restarting {source_name} -> {target_name}.", flush=True)
                            retry_segment = True
                            break
                    if retry_segment:
                        continue
                    last_counts = counts
                    if now >= next_tick:
                        for index, (wheel, finished, trim) in enumerate(zip(wheels, done, cfg.STRAIGHT_PWM_TRIM)):
                            if not finished:
                                rpm, _ = wheel.encoder.sample(now)
                                duties[index] = wheel.drive(rpm, 0.1, trim)
                        next_tick = now + 0.1
            time.sleep(0.01)
    finally:
        try:
            for wheel in wheels:
                wheel.close()
        finally:
            gpio.cleanup()


def wait_for_card(card_id, require_clear, gpio, vision_state):
    clear_since = None
    ready = not require_clear
    while True:
        stamp, _, hand, marker = vision_state()
        now = time.monotonic()
        if gpio.input(cfg.STOP_PIN) == gpio.LOW:
            return False
        if now - stamp > 0.75:
            print("Stopped: camera frames stopped.", flush=True)
            return False
        if marker is None:
            if clear_since is None:
                clear_since = stamp
            elif stamp - clear_since >= 0.5:
                ready = True
        else:
            if ready and marker == card_id and hand != "fist":
                return True
            clear_since = None
        time.sleep(0.02)

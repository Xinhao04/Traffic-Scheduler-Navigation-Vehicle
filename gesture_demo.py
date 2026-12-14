# ECE 5725 | Gesture commands and red obstacle stops
"""Standalone PiTFT hand gesture and red obstacle driving demonstration."""
import argparse
from queue import SimpleQueue, Empty
from threading import Event, Thread
from time import monotonic

import config as cfg
from robot_test_nav import run_vision
from wheel_control_nav import make_wheels


class Demo:
    def __init__(self, spin_seconds):
        self.motion = "STOP"
        self.last_hand = None
        self.spin_seconds = spin_seconds
        self.until = 0

    def observe(self, now, red, hand):
        if red or hand == "fist":
            self.motion = "STOP"
        # Holding a peace sign should not restart the spin timer.
        elif hand and hand != self.last_hand:
            if hand == "palm":
                self.motion = "FORWARD"
            elif hand == "peace":
                self.motion = "SPIN"
                self.until = now + self.spin_seconds
        if hand:
            self.last_hand = hand

    def tick(self, now):
        if self.motion == "SPIN" and now >= self.until:
            self.motion = "STOP"


def main():
    import RPi.GPIO as gpio

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview", action="store_true")
    parser.add_argument("--bright-hand", type=int, default=cfg.BRIGHT_HAND)
    args = parser.parse_args()
    args.route = None
    args.key_status = "STOP"
    samples = SimpleQueue()
    stop = Event()

    def vision():
        try:
            run_vision(args, stop, lambda t, red, hand, marker: samples.put((t, red, hand)))
        finally:
            stop.set()

    worker = Thread(target=vision, daemon=True)
    demo = Demo(cfg.SPIN_SECONDS)
    wheels = []
    applied = "STOP"
    latest = 0
    gpio.setmode(gpio.BCM)
    try:
        gpio.setup(cfg.STOP_PIN, gpio.IN, pull_up_down=gpio.PUD_UP)
        wheels.extend(make_wheels(gpio))
        worker.start()
        while not stop.wait(0.02):
            if gpio.input(cfg.STOP_PIN) == gpio.LOW:
                print("Stopped: quit button.", flush=True)
                break
            now = monotonic()
            try:
                while True:
                    latest, red, hand = samples.get_nowait()
                    demo.observe(latest, red, hand)
            except Empty:
                pass
            if now - latest > 0.75:
                demo.motion = "STOP"
            demo.tick(now)
            if demo.motion == applied:
                if applied == "FORWARD" and now - last_update >= 0.05:
                    readings = []
                    for i, wheel in enumerate(wheels):
                        rpm, count = wheel.encoder.sample(now)
                        if count != counts[i]:
                            counts[i], last_pulses[i] = count, now
                        duty = cfg.MAX_DUTY
                        if len(wheel.encoder.samples) >= 5:
                            duty = wheel.drive(rpm, now - last_update,
                                               trim=cfg.STRAIGHT_PWM_TRIM[i])
                        readings.append(f"{'AB'[i]}: {rpm:.1f} RPM, {count} pulses, PWM {duty:.0%}")
                    last_update = now
                    if now >= next_log:
                        print(" | ".join(readings), flush=True)
                        next_log = now + 0.5
                    stalled = ["AB"[i] for i, t in enumerate(last_pulses)
                               if now - t >= cfg.NO_PULSE_TIMEOUT]
                    if stalled:
                        for wheel in wheels:
                            wheel.stop_motion()
                        demo.motion = applied = args.key_status = "STOP"
                        print(f"STOP: no encoder pulses on {', '.join(stalled)}", flush=True)
                continue
            for wheel in wheels:
                wheel.stop_motion()
            if demo.motion != "STOP":
                spinning = demo.motion == "SPIN"
                for i, wheel in enumerate(wheels):
                    wheel.set_direction(-1 if spinning and i == 0 else 1)
                for i, wheel in enumerate(wheels):
                    duty = cfg.SPIN_DUTY if spinning else cfg.MAX_DUTY
                    wheel.pwm.ChangeDutyCycle(100 * duty)
            if demo.motion == "FORWARD":
                last_update = next_log = now
                counts = [wheel.encoder.read_count() for wheel in wheels]
                last_pulses = [now, now]
            applied = args.key_status = demo.motion
            print(applied, flush=True)
    finally:
        stop.set()
        for wheel in wheels:
            wheel.stop_motion()
            wheel.close()
        gpio.cleanup()
        if worker.is_alive():
            worker.join(timeout=2)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass

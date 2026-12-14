# ECE 5725 | Settings for our two-wheel chassis
# BCM pin order: PWM, IN1, IN2, encoder
LEFT_PINS = (19, 5, 6, 13)
RIGHT_PINS = (16, 20, 21, 12)
STOP_PIN = 27
CAMERA_INDEX = 0
TOUCH_DEVICE = "/dev/input/event4"
BRIGHT_HAND = 150

WHEEL_DIAMETER = 0.063  # meters
TRACK_WIDTH = 0.132
PULSES_PER_TURN = 21
TARGET_RPM = 80
KP = 0.01
KI = 0.01
MAX_DUTY = 0.85
PWM_HZ = 50
CALIBRATION_RPM = 80.0
BASE_DUTIES = (0.7414, 0.7342)
STRAIGHT_PWM_TRIM = (0.02, -0.02)  # Wiring order: A, B.
NO_PULSE_TIMEOUT = 2.0

# Estimated travel time and actual motor timing are separate.
PLANNING_SPEED = 0.25  # m/s
TURN_COST_SECONDS = 1.0
PIVOT_SECONDS = 1.1
PIVOT_DUTY = 0.88
SPIN_SECONDS = 8.0
SPIN_DUTY = 0.88

from collector import Collector
from line_sensor import LineSensor
from robot import Robot
from stepper_motor import StepperMotor

# Size
WHEEL_DIAMETER_CM = 8.7
WHEELBASE_CM = 23.3


# Speed and acceleration
START_SPEED_CM_S = 4
ACCELERATION_CM_S2 = 80
# One wheel. Must be above ACCELERATION_CM_S2, as steering comes on top of it
WHEEL_ACCELERATION_CM_S2 = 500

MAX_WHEEL_SPEED_CM_S = 90

# Motor current (PWM, 0-1)
MIN_PWM_PCT = 0.2
MAX_PWM_PCT = 0.4
# A wheel reaches MAX_PWM_PCT at this speed
FULL_PWM_SPEED_CM_S = 50

# Line following
KP = 1
KD = 0.3

D_DISTANCE_CM = 1.0

# Below this a sensor sees floor (0 = floor, 1000 = line)
NOISE_FLOOR = 100

# Steer with the middle four, as the side lines at a junction would pull the robot off course
STEER_CHANNELS = (2, 3, 4, 5)

left = StepperMotor([0, 1, 2, 3], pwm_pct=0.2, frequency=18_000, mode="full")
right = StepperMotor([4, 5, 6, 7], pwm_pct=0.2, frequency=18_000, mode="full")

# positions: negative = left, positive = right
sensor = LineSensor(
    select_pins=(12, 14, 15), com_pin=26, positions=(-7, -5, -3, -1, 1, 3, 5, 7)
)

robot = Robot(
    left,
    right,
    sensor,
    kp=KP,
    kd=KD,
    d_distance_cm=D_DISTANCE_CM,
    noise_floor=NOISE_FLOOR,
    steer_channels=STEER_CHANNELS,
    full_turn_when_lost=True,
    wheel_diameter_cm=WHEEL_DIAMETER_CM,
    wheelbase_cm=WHEELBASE_CM,
    invert_left=True,
    invert_right=True,
    start_speed_cm_s=START_SPEED_CM_S,
    acceleration_cm_s2=ACCELERATION_CM_S2,
    wheel_acceleration_cm_s2=WHEEL_ACCELERATION_CM_S2,
    min_pwm_pct=MIN_PWM_PCT,
    max_pwm_pct=MAX_PWM_PCT,
    full_pwm_speed_cm_s=FULL_PWM_SPEED_CM_S,
    max_wheel_speed_cm_s=MAX_WHEEL_SPEED_CM_S,
)

collector = Collector(magnet_pin=13, magnet_servo_pin=9, pusher_servo_pin=8, lifter_servo_pin=10)

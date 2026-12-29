from src.line_sensor import LineSensor
from src.robot import Robot
from src.stepper_motor import StepperMotor
import machine, time
# Core voltage 1.10 -> 1.15 V, required for 200 MHz
machine.mem32[0x40064000] = (machine.mem32[0x40064000] & ~0xF0) | (0b1100 << 4)
time.sleep_ms(10)
machine.freq(200_000_000)

# Size
WHEEL_DIAMETER_CM = 12.7
WHEELBASE_CM = 16.8

# Speed and acceleration
START_SPEED_CM_S = 40
ACCELERATION_CM_S2 = 50
# One wheel. Must be above ACCELERATION_CM_S2, as steering comes on top of it
WHEEL_ACCELERATION_CM_S2 = 400
MAX_WHEEL_SPEED_CM_S = 150

# Motor current (PWM, 0-1)
MIN_PWM_PCT = 0.2
MAX_PWM_PCT = 0.7
# A wheel reaches MAX_PWM_PCT at this speed
FULL_PWM_SPEED_CM_S = 60

# Line following
KP = 0.8
KD = 0.3

D_DISTANCE_CM = 1.0

# Below this a sensor sees floor (0 = floor, 1000 = line)
NOISE_FLOOR = 100

left = StepperMotor([0, 1, 2, 3], pwm_pct=0.2, frequency=18_000, mode="full")
right = StepperMotor([4, 5, 6, 7], pwm_pct=0.2, frequency=18_000, mode="full")

# positions: negative = left, positive = right
sensor = LineSensor(
    select_pins=(8, 9, 10), com_pin=26, positions=(-7, -5, -3, -1, 1, 3, 5, 7)
)

robot = Robot(
    left,
    right,
    sensor,
    kp=KP,
    kd=KD,
    d_distance_cm=D_DISTANCE_CM,
    noise_floor=NOISE_FLOOR,
    wheel_diameter_cm=WHEEL_DIAMETER_CM,
    wheelbase_cm=WHEELBASE_CM,
    invert_left=False,
    invert_right=False,
    start_speed_cm_s=START_SPEED_CM_S,
    acceleration_cm_s2=ACCELERATION_CM_S2,
    wheel_acceleration_cm_s2=WHEEL_ACCELERATION_CM_S2,
    min_pwm_pct=MIN_PWM_PCT,
    max_pwm_pct=MAX_PWM_PCT,
    full_pwm_speed_cm_s=FULL_PWM_SPEED_CM_S,
    max_wheel_speed_cm_s=MAX_WHEEL_SPEED_CM_S,
)

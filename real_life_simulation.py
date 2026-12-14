import sys
import time

sys.path.append("src")

from machine import ADC

from differential_drive import DifferentialDrive
from direction import get_direction
from route import build_route
from stepper_motor import StepperMotor


DROP_OFFS = ["WD1", "WD2", "WD3", "WD4", "WD5"]

LEFT_ADC_PIN = 28
RIGHT_ADC_PIN = 27
EMERGENCY_ADC_PIN = 26

LINE_THRESHOLD = 50_000
JUNCTION_THRESHOLD = 50_000

TEST_PWM = 0.2

left_motor = StepperMotor(
    [0, 1, 2, 3], pwm_pct=TEST_PWM, frequency=18_000, mode="half"
)
right_motor = StepperMotor(
    [4, 5, 6, 7], pwm_pct=TEST_PWM, frequency=18_000, mode="half"
)

robot = DifferentialDrive(
    left_motor,
    right_motor,
    wheel_diameter_cm=8.7,
    wheelbase_cm=23.3,
    invert_left=False,
    invert_right=False,
)

left_sensor = ADC(LEFT_ADC_PIN)
right_sensor = ADC(RIGHT_ADC_PIN)
emergency_sensor = ADC(EMERGENCY_ADC_PIN)


def read_track_sensors():
    return left_sensor.read_u16(), right_sensor.read_u16(), emergency_sensor.read_u16()


def move_forward():
    left, right, emergency = read_track_sensors()
    return left > LINE_THRESHOLD and 0 < right < 65_535


def move_backward():
    left, right, emergency = read_track_sensors()
    return left < 20_000 and 0 < right < 65_535


def turn_right():
    left, right, emergency = read_track_sensors()
    return right > LINE_THRESHOLD and 10_000 < left < 65_535


def turn_left():
    left, right, emergency = read_track_sensors()
    return right < 20_000 and 10_000 < left < 65_535


def emergency_stop():
    left, right, emergency = read_track_sensors()
    return emergency < 400


def is_junction():
    left, right, emergency = read_track_sensors()
    return left >= JUNCTION_THRESHOLD and right >= JUNCTION_THRESHOLD


def stop_and_wait(seconds=1):
    robot.stop()
    time.sleep(seconds)


def leave_junction():
    robot.drive_cm(
        5,
        direction="forward",
        speed_cm_s=10,
        start_speed_cm_s=4,
        acceleration_cm_s2=15,
    )


def keep_following_forward():
    return move_forward() and not is_junction() and not emergency_stop()


def keep_following_backward():
    return move_backward() and not emergency_stop()


def keep_turning_right():
    return turn_right() and not emergency_stop()


def keep_turning_left():
    return turn_left() and not emergency_stop()


def follow_to_next_junction():
    junction_reads = 0

    while True:
        if emergency_stop():
            robot.stop()
            raise RuntimeError("Emergency stop activated")

        if is_junction():
            junction_reads += 1
            if junction_reads >= 3:
                robot.stop()
                return
        else:
            junction_reads = 0

        if move_forward():
            robot.drive_while(
                keep_following_forward,
                speed_cm_s=30,
                start_speed_cm_s=5,
                acceleration_cm_s2=15,
                deceleration_cm_s2=60,
                check_every=5,
            )
        elif move_backward():
            robot.drive_while(
                keep_following_backward,
                direction="backward",
                speed_cm_s=30,
                start_speed_cm_s=5,
                acceleration_cm_s2=15,
                deceleration_cm_s2=60,
                check_every=5,
            )
        elif turn_right():
            robot.turn_while(
                keep_turning_right,
                "right",
                speed_cm_s=10,
                start_speed_cm_s=4,
                deceleration_cm_s2=60,
                check_every=2,
            )
        elif turn_left():
            robot.turn_while(
                keep_turning_left,
                "left",
                speed_cm_s=10,
                start_speed_cm_s=4,
                deceleration_cm_s2=60,
                check_every=2,
            )
        else:
            robot.stop()


def turn_for_direction(direction):
    if direction == "straight":
        robot.drive_cm(
            3,
            direction="forward",
            speed_cm_s=10,
            start_speed_cm_s=4,
            acceleration_cm_s2=15,
        )
    elif direction == "left":
        robot.turn_in_place(
            90,
            "left",
            speed_cm_s=8,
            start_speed_cm_s=4,
            acceleration_cm_s2=12,
        )
    elif direction == "right":
        robot.turn_in_place(
            90,
            "right",
            speed_cm_s=8,
            start_speed_cm_s=4,
            acceleration_cm_s2=12,
        )
    elif direction == "u-turn":
        robot.turn_in_place(
            180,
            "left",
            speed_cm_s=8,
            start_speed_cm_s=4,
            acceleration_cm_s2=12,
        )


def deliver_package():
    robot.stop()
    print("Package delivered")
    time.sleep(2)


route = build_route("P1", DROP_OFFS, "P2")
print("Route:", " -> ".join(route))

stop_and_wait(2)

for index in range(len(route) - 1):
    previous_node = route[index - 1] if index > 0 else None
    current_node = route[index]
    next_node = route[index + 1]

    if index == 0:
        leave_junction()
    else:
        turn = get_direction(previous_node, current_node, next_node)
        print("At", current_node, "turn:", turn)
        turn_for_direction(turn)

    follow_to_next_junction()

    if next_node in DROP_OFFS:
        print("Arrived at drop-off:", next_node)
        deliver_package()

robot.stop()
print("Delivery complete at", route[-1])

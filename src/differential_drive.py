import _thread
import gc
import math
from array import array
from time import sleep_us, ticks_add, ticks_diff, ticks_us

from micropython import const

MAX_UNRAMPED_PWM_PCT = 0.2

# Index of each value in the array the two cores share
RUNNING = const(0)  # 1 while driving, either core sets it to 0 to stop
LEFT_DELAY = const(1)  # us between steps, negative = backward, 0 = stand still
RIGHT_DELAY = const(2)
LEFT_PWM = const(3)  # 16384 = 100%
RIGHT_PWM = const(4)
LEFT_STEPS = const(5)
RIGHT_STEPS = const(6)
HEARTBEAT = const(7)  # core 1 counts it up every loop to show it is alive
MAX_LATE_US = const(8)  # jitter: the latest a step has been
SLOWEST_LOOP_US = const(9)
CORE1_DONE = const(10)
SHARED_SIZE = const(11)

CORE1_TIMEOUT_US = const(100_000)
MIN_WHEEL_SPEED_CM_S = 0.5


def _approach(value, target, max_change):
    # Limits how fast the speed changes, as a stepper loses steps if its speed jumps
    if target > value + max_change:
        return value + max_change
    if target < value - max_change:
        return value - max_change
    return target


class DifferentialDrive:
    def __init__(
        self,
        left,
        right,
        wheel_diameter_cm=8.65,
        wheelbase_cm=23.7,
        invert_left=False,
        invert_right=False,
        start_speed_cm_s=4,
        acceleration_cm_s2=30,
        min_pwm_pct=0.15,
        max_pwm_pct=0.3,
        wheel_acceleration_cm_s2=50,
        full_pwm_speed_cm_s=50,
        max_wheel_speed_cm_s=100,
    ):
        self.left_motor = left
        self.right_motor = right
        # -1 if the motor is mounted mirrored
        self.left_sign = -1 if invert_left else 1
        self.right_sign = -1 if invert_right else 1

        self.wheel_diameter_cm = wheel_diameter_cm
        self.wheelbase_cm = wheelbase_cm
        self.wheel_circumference_cm = math.pi * wheel_diameter_cm
        self.steps_per_revolution = 200 * len(left.step_sequence) // 4
        self.distance_per_step = self.wheel_circumference_cm / self.steps_per_revolution

        self._check_acceleration(acceleration_cm_s2)
        self._check_acceleration(wheel_acceleration_cm_s2)
        self.acceleration_cm_s2 = acceleration_cm_s2
        self.wheel_acceleration_cm_s2 = wheel_acceleration_cm_s2

        # PWM rises with speed between these two, so the coils don't overheat at low speed
        if not 0 < start_speed_cm_s < full_pwm_speed_cm_s:
            raise ValueError("start_speed_cm_s must be between 0 and full_pwm_speed_cm_s.")
        self.start_speed_cm_s = start_speed_cm_s
        self.full_pwm_speed_cm_s = full_pwm_speed_cm_s
        self._check_pwm(min_pwm_pct, max_pwm_pct)
        self.min_pwm_scale = int(min_pwm_pct * 16384)  # 16384 = 100%
        self.max_pwm_scale = int(max_pwm_pct * 16384)

        # max_speed is what the code can step, max_wheel_speed is what the motors can follow
        self._min_delay_us = max(left.min_delay_us, right.min_delay_us)
        self.max_speed_cm_s = self.distance_per_step * 1_000_000 / self._min_delay_us
        if max_wheel_speed_cm_s is None:
            max_wheel_speed_cm_s = self.max_speed_cm_s
        if not 0 < max_wheel_speed_cm_s <= self.max_speed_cm_s:
            raise ValueError("max_wheel_speed_cm_s must be between 0 and %d." % self.max_speed_cm_s)
        self.max_wheel_speed_cm_s = max_wheel_speed_cm_s

        self.max_late_us = 0
        self.slowest_loop_us = 0
        self._shared = array("i", [0] * SHARED_SIZE)
        self._core1_error = None
        self.stop()

    def _check_acceleration(self, acceleration_cm_s2):
        if acceleration_cm_s2 <= 0:
            raise ValueError("Acceleration must be greater than 0.")

    def _check_pwm(self, min_pwm_pct, max_pwm_pct):
        if not 0 < min_pwm_pct <= 1 or not 0 < max_pwm_pct <= 1:
            raise ValueError("PWM must be between 0 and 1.")
        if min_pwm_pct > MAX_UNRAMPED_PWM_PCT:
            raise ValueError("min_pwm_pct must not be above %s without ramping." % MAX_UNRAMPED_PWM_PCT)
        if min_pwm_pct > max_pwm_pct:
            raise ValueError("min_pwm_pct must not be bigger than max_pwm_pct.")

    def drive(self, speed_cm_s, distance_cm=None, direction="forward", end_speed_cm_s=0, until=None, acceleration_cm_s2=None):
        # distance_cm=None: drive until until() returns True
        if direction not in ["forward", "backward"]:
            raise ValueError("Direction must be 'forward' or 'backward'.")
        sign = 1 if direction == "forward" else -1
        self.move(lambda: (sign, sign), speed_cm_s, distance_cm, end_speed_cm_s, until, acceleration_cm_s2)

    def driven_cm(self):
        # Average of the two wheels in the current move
        return (self._shared[LEFT_STEPS] + self._shared[RIGHT_STEPS]) * self.distance_per_step / 2

    def move(self, steer, speed_cm_s, distance_cm=None, end_speed_cm_s=0, until=None, acceleration_cm_s2=None):
        # Core 1 steers and ramps, core 0 steps the motors.
        # steer() returns (left factor, right factor): wheel speed = factor * base speed
        if not 0 < speed_cm_s <= self.max_speed_cm_s:
            raise ValueError("speed_cm_s must be between 0 and %d." % self.max_speed_cm_s)
        if not 0 <= end_speed_cm_s <= self.max_speed_cm_s:
            raise ValueError("end_speed_cm_s must be between 0 and %d." % self.max_speed_cm_s)
        if distance_cm is not None and distance_cm <= 0:
            raise ValueError("distance_cm must be greater than 0, or None to drive until stopped.")
        if acceleration_cm_s2 is None:
            acceleration_cm_s2 = self.acceleration_cm_s2
        else:
            self._check_acceleration(acceleration_cm_s2)

        if self.current_speed_cm_s == 0:
            self.current_speed_cm_s = min(self.start_speed_cm_s, speed_cm_s)
            gc.collect()  # only from standstill, as no steps are taken meanwhile

        shared = self._shared
        for i in range(SHARED_SIZE):
            shared[i] = 0
        if self._wheel_cm_s is None:
            left_factor, right_factor = steer()
            left = self.current_speed_cm_s * left_factor
            right = self.current_speed_cm_s * right_factor
        else:
            # Chained move: continue at the last wheel speeds
            left, right = self._wheel_cm_s
        self._write_wheel(left, LEFT_DELAY, LEFT_PWM)
        self._write_wheel(right, RIGHT_DELAY, RIGHT_PWM)
        shared[RUNNING] = 1
        self._core1_error = None
        _thread.start_new_thread(
            self._core1_loop,
            (steer, speed_cm_s, distance_cm, end_speed_cm_s, until, acceleration_cm_s2, left, right),
        )

        finished = False
        try:
            self._core0_loop()
            finished = True
        finally:
            # Also runs on Ctrl-C: core 1 must stop, or it blocks the next move
            shared[RUNNING] = 0
            start = ticks_us()
            while not shared[CORE1_DONE] and ticks_diff(ticks_us(), start) < 200_000:
                sleep_us(100)
            if not finished or end_speed_cm_s == 0 or self._core1_error is not None or not shared[CORE1_DONE]:
                self.stop()
            self.max_late_us = shared[MAX_LATE_US]
            self.slowest_loop_us = shared[SLOWEST_LOOP_US]
        if not shared[CORE1_DONE]:
            raise RuntimeError("Core 1 did not stop. Reset the Pico.")
        if self._core1_error is not None:
            raise self._core1_error

    def _core1_loop(self, steer, speed_cm_s, distance_cm, end_speed_cm_s, until, acceleration_cm_s2, left, right):
        # Core 1: steers and ramps, about every 1 ms
        shared = self._shared
        try:
            half_step_cm = self.distance_per_step / 2
            wheel_acceleration = self.wheel_acceleration_cm_s2
            max_wheel_speed = self.max_wheel_speed_cm_s
            end_cm_s = max(end_speed_cm_s, self.start_speed_cm_s)
            base = self.current_speed_cm_s
            stopping = False
            beat = 0
            last_time = ticks_us()

            while shared[RUNNING]:
                left_factor, right_factor = steer()

                now = ticks_us()
                loop_us = ticks_diff(now, last_time)
                last_time = now
                if loop_us > shared[SLOWEST_LOOP_US]:
                    shared[SLOWEST_LOOP_US] = loop_us
                beat = (beat + 1) & 0xFFFF
                shared[HEARTBEAT] = beat
                dt = loop_us / 1_000_000

                # 1. Target for the base speed
                if not stopping and until is not None and until():
                    stopping = True
                if distance_cm is None:
                    target = speed_cm_s
                else:
                    remaining_cm = distance_cm - (shared[LEFT_STEPS] + shared[RIGHT_STEPS]) * half_step_cm
                    if remaining_cm <= 0:
                        break
                    # Fastest speed we can still brake from: v^2 = v_end^2 + 2*a*s
                    target = min(speed_cm_s, math.sqrt(end_cm_s * end_cm_s + 2 * acceleration_cm_s2 * remaining_cm))
                if stopping:
                    if base <= end_cm_s:
                        break
                    target = end_cm_s

                # 2. Ramp the base speed
                base = _approach(base, target, acceleration_cm_s2 * dt)
                self.current_speed_cm_s = base

                # 3. Speed of each wheel. Both are scaled down if one is too fast, to keep the same curve
                left_target = base * left_factor
                right_target = base * right_factor
                fastest = max(abs(left_target), abs(right_target))
                if fastest > max_wheel_speed:
                    scale = max_wheel_speed / fastest
                    left_target *= scale
                    right_target *= scale

                # 4. Ramp each wheel
                max_change = wheel_acceleration * dt
                left = _approach(left, left_target, max_change)
                right = _approach(right, right_target, max_change)

                # 5. Send to core 0
                self._write_wheel(left, LEFT_DELAY, LEFT_PWM)
                self._write_wheel(right, RIGHT_DELAY, RIGHT_PWM)

            # Clean up memory while core 0 still steps, not between two chained moves
            if end_speed_cm_s > 0 and shared[RUNNING]:
                gc.collect()
        except Exception as e:
            self._core1_error = e
        finally:
            self._wheel_cm_s = (left, right)
            shared[RUNNING] = 0
            shared[CORE1_DONE] = 1

    def _write_wheel(self, speed_cm_s, delay_index, pwm_index):
        speed = abs(speed_cm_s)
        fraction = (speed - self.start_speed_cm_s) / (self.full_pwm_speed_cm_s - self.start_speed_cm_s)
        fraction = min(max(fraction, 0), 1)
        self._shared[pwm_index] = int(self.min_pwm_scale + (self.max_pwm_scale - self.min_pwm_scale) * fraction)

        if speed < MIN_WHEEL_SPEED_CM_S:
            delay = 0
        else:
            delay = max(int(self.distance_per_step * 1_000_000 / speed), self._min_delay_us)
            if speed_cm_s < 0:
                delay = -delay
        self._shared[delay_index] = delay

    def _core0_loop(self):
        # Core 0: steps each wheel when its delay has passed.
        # Left and right are written out twice, as a function call would delay the steps
        shared = self._shared
        left, right = self.left_motor, self.right_motor
        left_sign, right_sign = self.left_sign, self.right_sign
        now = ticks_us()
        last_left = last_right = last_beat_time = now
        left_prev = right_prev = 0
        beat = shared[HEARTBEAT]
        while shared[RUNNING]:
            now = ticks_us()

            delay = shared[LEFT_DELAY]
            if delay == 0:
                last_left = now
            else:
                direction = left_sign
                if delay < 0:
                    delay = -delay
                    direction = -direction
                late = ticks_diff(now, last_left) - delay
                if late >= 0:
                    left.pwm_scale = shared[LEFT_PWM]
                    left.step(direction)
                    shared[LEFT_STEPS] += 1
                    if delay == left_prev and late > shared[MAX_LATE_US]:
                        shared[MAX_LATE_US] = late
                    left_prev = delay
                    if late > delay // 4:
                        last_left = now  # too late to catch up, start a new rhythm
                    else:
                        last_left = ticks_add(last_left, delay)

            delay = shared[RIGHT_DELAY]
            if delay == 0:
                last_right = now
            else:
                direction = right_sign
                if delay < 0:
                    delay = -delay
                    direction = -direction
                late = ticks_diff(now, last_right) - delay
                if late >= 0:
                    right.pwm_scale = shared[RIGHT_PWM]
                    right.step(direction)
                    shared[RIGHT_STEPS] += 1
                    if delay == right_prev and late > shared[MAX_LATE_US]:
                        shared[MAX_LATE_US] = late
                    right_prev = delay
                    if late > delay // 4:
                        last_right = now
                    else:
                        last_right = ticks_add(last_right, delay)

            # Stop if core 1 hangs
            if shared[HEARTBEAT] != beat:
                beat = shared[HEARTBEAT]
                last_beat_time = now
            elif ticks_diff(now, last_beat_time) > CORE1_TIMEOUT_US:
                raise RuntimeError("Core 1 stopped steering, motors stopped.")

    def stop(self):
        self.left_motor.stop()
        self.right_motor.stop()
        self.current_speed_cm_s = 0
        self._wheel_cm_s = None

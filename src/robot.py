import math

from differential_drive import DifferentialDrive

TURN_SPEED_CM_S = 20
# sensor_turn(): a new line counts when it is this far out
TURN_ARM = 0.5
# sensor_turn(): stop when the line is this close to the middle
TURN_CENTER = 0.05


class Robot(DifferentialDrive):

    def __init__(self, left, right, sensor, kp, kd, d_distance_cm, noise_floor, steer_channels=None,
                 full_turn_when_lost=False, **drive_settings):
        super().__init__(left, right, **drive_settings)
        self.sensor = sensor
        self.kp = kp
        self.kd = kd
        self.d_distance_cm = d_distance_cm
        self.noise_floor = noise_floor
        self.steer_channels = steer_channels  # sensors used for steering, None = all
        self.full_turn_when_lost = full_turn_when_lost
        self._reset_line_memory()

    def follow_line(self, speed_cm_s, distance_cm=None, end_speed_cm_s=0, until=None, acceleration_cm_s2=None, kp=None,
                    kd=None):
        # distance_cm=None: follow until until() returns True
        if kp is not None:
            self.kp = kp
        if kd is not None:
            self.kd = kd

        if self.sensor.min_value is None:
            raise ValueError("Line sensor is not calibrated, run calibrate.py.")
        if self.current_speed_cm_s == 0:
            self._reset_line_memory()
        else:
            self.d_start_error = None
        self.move(self.steer_along_line, speed_cm_s, distance_cm, end_speed_cm_s, until, acceleration_cm_s2)

    def sensor_turn(self, direction, skip_lines=0):
        # Turn on the spot until the next line is under the middle of the sensor
        if direction not in ("left", "right"):
            raise ValueError("Direction must be 'left' or 'right'.")
        if self.sensor.min_value is None:
            raise ValueError("Line sensor is not calibrated, run calibrate.py.")
        self.turn_side = -1 if direction == "left" else 1
        self.turn_lines_left = skip_lines + 1
        self.turn_coming = False
        self.turn_found = None
        self.move(self._turn_steer, TURN_SPEED_CM_S, until=self._turn_finished)
        return self.turn_found

    def _turn_steer(self):
        # move() calls this on core 1
        if self.turn_found is not None:
            return 0, 0
        if self.driven_cm() > math.pi * self.wheelbase_cm:
            self.turn_found = False  # a whole circle and no line
            return 0, 0
        error = self.sensor.read_position(self.noise_floor)
        to_go = None if error is None else error * self.turn_side
        if to_go is not None:
            if not self.turn_coming and to_go > TURN_ARM:
                self.turn_coming = True  # a new line, the old one leaves on the other side
            elif self.turn_coming and to_go <= TURN_CENTER:
                self.turn_coming = False
                self.turn_lines_left -= 1
                if self.turn_lines_left == 0:
                    self.turn_found = True
                    return 0, 0

        # Slow down evenly when the line we stop on comes in
        factor = 1.0
        if self.turn_coming and self.turn_lines_left == 1:
            slowest = self.start_speed_cm_s / TURN_SPEED_CM_S
            closeness = 0 if to_go is None else min(max(to_go, 0), 1)  # line briefly lost: go slow
            factor = slowest + (1 - slowest) * closeness
        return self.turn_side * factor, -self.turn_side * factor

    def _turn_finished(self):
        return self.turn_found is not None

    def _reset_line_memory(self):
        self.last_error = 0.0  # last seen error, used while no sensor sees the line
        self.d_start_error = None  # None = start a new D measurement
        self.d_start_cm = 0.0
        self.derivative = 0.0  # change in error per cm

    def steer_along_line(self):
        # move() calls this on core 1 about every 1 ms
        error = self.sensor.read_position(self.noise_floor, self.steer_channels)  # -1.0 to 1.0, None = line lost

        if error is None:
            if self.full_turn_when_lost:
                # Line lost: turn fully towards the side it was last on
                error = -1.0 if self.last_error < 0 else 1.0
            else:
                # Line lost: keep steering the way we did
                error = self.last_error
            self.d_start_error = None
            self.derivative = 0.0
        else:
            self.last_error = error

            # D = change in error / change in distance
            driven_cm = self.driven_cm()
            if self.d_start_error is None:
                self.d_start_error = error
                self.d_start_cm = driven_cm
            elif driven_cm - self.d_start_cm >= self.d_distance_cm:
                self.derivative = (error - self.d_start_error) / (driven_cm - self.d_start_cm)
                self.d_start_error = error
                self.d_start_cm = driven_cm

        # P turns towards the line, D works against the error changing
        correction = self.kp * error + self.kd * self.derivative
        return 1 + correction, 1 - correction

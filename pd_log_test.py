from array import array

from robot import Robot
from robot_config import robot

# Records what the PD controller does while following the line, then prints it as CSV.
# Why a wrapper and not changes in robot.py: the logging can be thrown away without touching the robot code

print("KP =", robot.kp, " KD =", robot.kd)  # check that the Pico really has the new robot_config.py

N = 2000  # samples kept
EVERY = 5  # log every 5th steering call (~5 ms), so 2000 samples is ~10 s
cm_log = array("f", [0] * N)
error_log = array("f", [0] * N)
deriv_log = array("f", [0] * N)
count_log = array("b", [0] * N)

calls = 0
samples = 0
lost = 0  # steering calls where no sensor saw the line

def logged_steer():
    global calls, samples, lost
    # Why Robot.steer_along_line and not robot.steer_along_line: the REPL keeps the robot object between
    # runs, so after a first run robot.steer_along_line is already logged_steer and would call itself forever
    left, right = Robot.steer_along_line(robot)
    calls += 1
    if robot.sensor.line_count == 0:
        lost += 1
    if calls % EVERY == 0 and samples < N:
        correction = (left - right) / 2
        # correction = KP * error + KD * derivative, so the error can be worked out from it
        cm_log[samples] = robot.driven_cm()
        error_log[samples] = (correction - robot.kd * robot.derivative) / robot.kp
        deriv_log[samples] = robot.derivative
        count_log[samples] = robot.sensor.line_count
        samples += 1
    return left, right


# Why this works: follow_line() uses self.steer_along_line, and an instance attribute wins over the method
robot.steer_along_line = logged_steer
try:
    robot.follow_line(20, 200)
finally:
    del robot.steer_along_line  # back to the normal method, also after Ctrl-C

print("Line lost in", lost, "of", calls, "steering calls (%.1f%%)" % (100 * lost / max(calls, 1)))
print("cm,error,derivative,line_count")
for i in range(samples):
    print("%.2f,%.3f,%.4f,%d" % (cm_log[i], error_log[i], deriv_log[i], count_log[i]))
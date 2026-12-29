import time, sys
from machine import ADC, Pin

sys.path.insert(0, "src")

from legacy.differential_drive import DifferentialDrive
from robot_config_logistic import WHEEL_DIAMETER_CM, WHEELBASE_CM, left, right

robot = DifferentialDrive(left, right, wheel_diameter_cm=WHEEL_DIAMETER_CM, wheelbase_cm=WHEELBASE_CM)

adc = ADC(28)

led = Pin(16, Pin.OUT)

led.on()

TURN_AT = 2500  # ms before the turn starts
TOTAL_DEG = 180
STEP_DEG = 1

sys.stdin.readline()  # wait for "start" from the PC
start = time.ticks_ms()

while time.ticks_diff(time.ticks_ms(), start) < TURN_AT:
    time.sleep_ms(10)

angle = 0
while angle < TOTAL_DEG:
    t = time.ticks_diff(time.ticks_ms(), start)
    print(f"{t},{angle},{adc.read_u16()},{adc.read_u16() < 15_000}")
    robot.turn_in_place(STEP_DEG, "left", speed_cm_s=13.7, start_speed_cm_s=13.7)
    angle += STEP_DEG

for i in range(200):
    t = time.ticks_diff(time.ticks_ms(), start)
    print(f"{t},{angle},{adc.read_u16()},{adc.read_u16() < 15_000}")
    time.sleep_ms(10)
angle = 180
while angle > 0:
    t = time.ticks_diff(time.ticks_ms(), start)
    print(f"{t},{angle},{adc.read_u16()},{adc.read_u16() < 15_000}")
    robot.turn_in_place(STEP_DEG, "right", speed_cm_s=13.7, start_speed_cm_s=13.7)
    angle -= STEP_DEG

t = time.ticks_diff(time.ticks_ms(), start)
print(f"{t},{angle},{adc.read_u16()},{adc.read_u16() < 15_000}")
print("done")

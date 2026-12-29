# Mobile robots, 1st semester project

Two robots, one Raspberry Pi Pico each. One drives fast, the other one delivers packages. We built
them for our semester project in Robotics at the University of Southern Denmark (SDU), and
**won the class competition** on 17 December 2026 with 20 out of 27 points 🏆

![Our two robots: the racer, which looks like a race car, and the logistics robot, wrapped as a Christmas present with a Santa beard and hat](docs/images/robots.jpg)

| The racer | The logistics robot |
| :---: | :---: |
| ![CAD model of the racer, which looks like a race car](docs/images/racer.png) | [![The logistics robot wrapped as a Christmas present, at a package dispenser](docs/images/logistics.png)](https://youtu.be/-EaR4R5J6GY) |
| 21 laps in 5 minutes, fastest lap 12.7 s ([video](https://youtube.com/shorts/9NoKLFq1xlI?feature=share)) | 10 out of 10 packages delivered ([video](https://youtu.be/-EaR4R5J6GY)) |

## The racer

Follows a black line as fast as it can. We designed it from scratch with big 130 mm wheels, a short
wheelbase and a low centre of mass. It also has a rear spoiler, and the on/off switch looks like an
exhaust.

Eight IR sensors find the line and a PD controller steers after it. The track is split into five
parts with their own speed, so it can do 150 cm/s on the long straight and still make it through the
turns.

## The logistics robot

Picks up packages with a homemade electromagnet, stores five at a time and drops them off at the
right spots. The track is stored as a graph. Dijkstra's algorithm finds the shortest path, and the
robot always goes to the nearest drop-off next.

It was almost Christmas, so we wrapped it as a present and gave it a Santa beard and a hat.

## How it works

![System diagram: battery, PanzaBoard with the Pico, motors, sensors and collector](docs/images/system-diagram.png)

Stepper motors lose steps if the timing is off, and MicroPython likes to take small breaks to clean
up its memory. So we use both cores on the Pico: one only steps the motors, and the other reads the
sensors and does the math.

![The work split between the two cores](docs/images/two-cores.png)

## The code

Everything is written in MicroPython. The robots share the same code, and each has its own config
file.

| File | What it does |
| --- | --- |
| [`src/differential_drive.py`](src/differential_drive.py) | Two-core motor control, speed ramps |
| [`src/line_sensor.py`](src/line_sensor.py) | Reads and calibrates the eight sensors |
| [`src/robot.py`](src/robot.py) | Line following and turning |
| [`src/collector.py`](src/collector.py) | Electromagnet and servos |
| [`racer_main.py`](racer_main.py) | The race program |
| [`logistic_main.py`](logistic_main.py) | The logistics program |
| [`logistics/`](logistics) | The track as a graph, route planning and turn directions |
| [`calibrate.py`](calibrate.py) | Calibrates the sensors, run it before the first drive |
| [`Tests/`](Tests) | Small programs to test one part at a time |

To run a robot, rename `racer_main.py` or `logistic_main.py` to `main.py` and upload the whole project
to the Pico. `calibrate.py` has one import line for each robot, so pick the right one first.

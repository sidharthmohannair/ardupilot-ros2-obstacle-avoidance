# ArduPilot Obstacle Avoidance with ROS2 and Lidar

![Flight paths from above: without avoidance the drone hits a wall, with avoidance it flies around the obstacles to the goal](docs/images/flight_paths.png)

A simulated ArduPilot drone flies to a goal and finds its own way around obstacles. It has no map. It sees the obstacles during the flight, with a 360 degree lidar. It uses ROS2 Humble, MAVROS, Gazebo Harmonic and ArduPilot's own avoidance, called BendyRuler.

In simulation it reached the goal on all 12 test courses. The closest it came to an obstacle was 1.4 m, measured from the propeller tips.

It is a simple start for beginners: two short Python programs and one settings file. It flies at a constant height, around obstacles that do not move. What it cannot do is listed in [Limits and what comes next](#limits-and-what-comes-next).

---

## What you need

- Ubuntu 22.04
- ArduPilot Copter 4.5.7: [SimToFly 1.3](https://simtofly.github.io/simtofly-guide/phase-1-simulation/1.3-ardupilot-sitl/)
- Gazebo Harmonic and the `ardupilot_gazebo` plugin: [SimToFly 1.5](https://simtofly.github.io/simtofly-guide/phase-1-simulation/1.5-gazebo-simulation/)
- ROS2 Humble and MAVROS: [SimToFly 2.1](https://simtofly.github.io/simtofly-guide/phase-2-ros2/2.1-ros2-installation/) and [2.2](https://simtofly.github.io/simtofly-guide/phase-2-ros2/2.2-mavros-setup/)

Install the Gazebo bridge and the extra MAVROS plugins:

```bash
sudo apt install ros-humble-ros-gzharmonic-bridge ros-humble-mavros-extras
```

**Note:** `ros-humble-ros-gz` is for the older Gazebo Fortress and conflicts with this bridge.

## Build

<!-- build -->
```bash
mkdir -p ~/avoidance_ws/src
cd ~/avoidance_ws/src
git clone https://github.com/sidharthmohannair/ardupilot-ros2-obstacle-avoidance.git
cd ~/avoidance_ws
source /opt/ros/humble/setup.bash
colcon build
```

## Run

**Terminal 1**, Gazebo:

<!-- gazebo -->
```bash
source ~/avoidance_ws/install/setup.bash
SHARE=$(ros2 pkg prefix --share obstacle_avoidance)
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$SHARE/models
gz sim -v4 -r $SHARE/worlds/obstacle_course.sdf
```

**Terminal 2**, ArduPilot:

<!-- ardupilot -->
```bash
cd ~/avoidance_ws
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --add-param-file=$HOME/avoidance_ws/src/ardupilot-ros2-obstacle-avoidance/obstacle_avoidance/config/avoidance.parm
```

**Terminal 3**, Gazebo bridge, MAVROS and lidar converter:

<!-- launch -->
```bash
source ~/avoidance_ws/install/setup.bash
ros2 launch obstacle_avoidance obstacle_avoidance.launch.py
```

**Terminal 4**, the flight:

<!-- fly -->
```bash
source ~/avoidance_ws/install/setup.bash
ros2 run obstacle_avoidance fly_to_goal
```

The flight prints (times removed, some lines left out):

```
[INFO] [fly_to_goal]: Mode GUIDED
[INFO] [fly_to_goal]: Waiting for ArduPilot to be ready, about 45 seconds
[INFO] [fly_to_goal]: Armed
[INFO] [fly_to_goal]: Taking off to 3.0 m
[INFO] [fly_to_goal]: Goal: East=0.0 North=25.0
[INFO] [fly_to_goal]: Goal 25.0 m, nearest obstacle 8.5 m
[INFO] [fly_to_goal]: Goal 22.3 m, nearest obstacle 5.6 m
[INFO] [fly_to_goal]: Goal 19.6 m, nearest obstacle 2.9 m
[INFO] [fly_to_goal]: Goal 11.4 m, nearest obstacle 2.4 m
[INFO] [fly_to_goal]: Goal 8.9 m, nearest obstacle 3.4 m
[INFO] [fly_to_goal]: Goal 1.2 m, nearest obstacle 6.9 m
[INFO] [fly_to_goal]: Goal reached
[INFO] [fly_to_goal]: Mode LAND
[INFO] [fly_to_goal]: Landed and disarmed
```

`Goal reached` and then `Landed and disarmed` means it worked.

![Gazebo: the drone in front of the first wall, then on its way around it](docs/images/gazebo_flight.png)

Your drone may take the other side of the wall. Both ways are equally good here, so the path is not the same in every flight.

## See the difference

Stop all terminals and start 1, 2 and 3 again. In terminal 2, turn the avoidance off:

```
param set OA_TYPE 0
```

Now start the flight in terminal 4. The drone flies straight into the first wall. After 30 seconds without progress it gives up and lands.

ArduPilot remembers this setting. Type `param set OA_TYPE 1` before the next flight.

## Try another goal

```bash
ros2 run obstacle_avoidance fly_to_goal --ros-args -p east:=8.0 -p north:=20.0
```

Start from a fresh simulator for every flight, because the goal is measured from the start point.

| Parameter | Default | Meaning |
|---|---|---|
| `east`, `north` | 0, 25 | The goal, in metres from the start |
| `altitude` | 3 | Flight height in metres. Only 3 is tested |
| `max_detour` | 15 | Gives up when the drone is this far from the straight line to the goal |
| `stuck_time` | 30 | Gives up after this many seconds without getting closer |

To build your own course, change the `obstacle_1`, `obstacle_2` and `obstacle_3` models in `worlds/obstacle_course.sdf` and run `colcon build` again.

---

## How it works

![Block diagram: Gazebo sends the lidar scan to the converter, MAVROS passes the distances and the goal to ArduPilot](docs/images/block_diagram.svg)

Green boxes are the two programs in this repo.

1. `lidar_to_ardupilot` takes the nearest distance in every 5 degree step, because ArduPilot accepts at most 72 distances. ROS counts angles anticlockwise and ArduPilot clockwise, so it also turns the order around. Without that, a wall on the left would appear on the right.
2. `fly_to_goal` takes off and sends the goal once.
3. ArduPilot looks up to 5 m ahead in many directions and takes one that is clear and still leads towards the goal.
4. `fly_to_goal` watches the flight. If something goes wrong, it lands the drone.

Three settings in `config/avoidance.parm` are easy to miss:

- **`GUID_OPTIONS 64`**: ArduPilot uses BendyRuler for a goal from ROS2 only with this setting.
- **`OA_DB_SIZE 500`**: ArduPilot remembers obstacles as points, and by default at most 100. When the memory is full, it ignores new obstacles without a message. With the default size and some of our trial settings, the drone hit a long wall. With 500 it did not.
- **`FS_GCS_ENABLE 5` with `SYSID_MYGCS 1`**: if MAVROS stops, ArduPilot gets no lidar data but keeps flying to the goal. In our test it hit the wall. With these settings it lands about 3 seconds after MAVROS stops.

Because of `SYSID_MYGCS 1`, `rc` commands typed in MAVProxy have no effect. Mode changes such as `mode land` still work.

## When something goes wrong

| What happened | What the drone did in our test |
|---|---|
| Lidar data stopped | Landed after 1 second without data |
| MAVROS stopped | ArduPilot landed by itself, in 3 of 3 flights |
| Goal closed in on all sides, or a dead end | Gave up and landed, without touching anything |
| Gap of 3 m | Did not use it, gave up and landed |
| Ctrl+C after arming, at takeoff, in flight, while landing | Landed |

**After MAVROS stops, the drone can still fly about 6 m** before it lands. A wall closer than that can be hit.

---

## Results

Each flight in a fresh simulator. Obstacles were walls, boxes and poles in different places.

| Course | Closest (m) | Path flown (m) | Straight line (m) |
|---|---|---|---|
| Two boxes and a pole | 2.0 | 28 | 25 |
| Two wide boxes | 2.1 | 33 | 25 |
| Goal to the north-east, box and two poles | 2.1 | 32 | 25 |
| Goal to the north-west, four poles | 2.0 | 29 | 25 |
| Six thin poles | 1.4 | 41 | 30 |
| One wall, 10 m wide | 2.0 | 34 | 25 |
| Goal to the east, two walls | 2.1 | 24 | 20 |
| Goal to the south, box and pole | 2.0 | 28 | 25 |
| Goal to the south-west, turned box and pole | 2.2 | 25 | 22 |
| Two turned boxes and a pole | 2.0 | 33 | 28 |
| Two very thin poles, 0.3 m | 2.0 | 27 | 25 |
| Two walls with a 4 m gap | 1.4 | 36 | 25 |

"Closest" is the distance from the propeller tips to the nearest obstacle, from the true position in Gazebo. ArduPilot tries to keep 2 m, but does not always manage it.

**Tested with:** Ubuntu 22.04, ROS2 Humble, MAVROS 2.14.0, ArduPilot Copter 4.5.7, Gazebo Harmonic 8.15. Also one flight with MAVROS 2.17.0, with a calculated lidar instead of Gazebo.

## Limits and what comes next

| Limit of this version | Idea for a next version |
|---|---|
| It reacts to what it sees. It does not plan the shortest way, and it gives up in dead ends | A path planner in Python that remembers a map |
| It needs a gap of about 6 m. 3 m was too narrow | Slower flight closer to obstacles |
| Obstacles must not move | Moving obstacles |
| The lidar is flat. It sees nothing above or below the drone | A 3D sensor |
| Simulation only, without wind | A real drone |

**Do not use this on a real drone as it is.** It has only been flown in simulation.

## Author

[Sidharth Mohan Nair](https://github.com/sidharthmohannair)

Part of the [SimToFly](https://simtofly.github.io/simtofly-guide/) tutorial series.

## License

[MIT](LICENSE)

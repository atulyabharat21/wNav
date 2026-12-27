# wnav: autonavigating warehouse bot (QBot Platform)

A* plans the route. A PPO policy follows it and avoids obstacles.
Simulation: ROS 2 Jazzy + Gazebo Harmonic (WSL2). Real robot: ROS 2 Humble on the QBot's Jetson.
Full explanation: `wnav_guide.pdf`.

## 1. First-time setup

Install ROS 2 Jazzy first (guide, Phase 0). Then:

```bash
mkdir -p ~/wnav_ws/src && cd ~/wnav_ws/src
unzip /mnt/c/Users/<you>/Downloads/wnav.zip
cd ~/wnav_ws && colcon build
echo "source ~/wnav_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Training environment (only for training and evaluation):

```bash
python3 -m venv ~/wnav_rl && source ~/wnav_rl/bin/activate
pip install torch --index-url https://download.pytorch.org/whl/cpu
pip install stable-baselines3==2.9.2 gymnasium==1.4.0 pyyaml numpy
deactivate
```

## 2. Run the simulation

In **every** new terminal:

```bash
source ~/.bashrc
```

Do not activate `wnav_rl` for any `ros2` or `colcon` command.

**Terminal 1: world and robot**

```bash
ros2 launch wnav sim.launch.py          # add headless:=true if the GUI is slow
```

**Terminal 2: manual test (before navigating)**

```bash
ros2 topic list
ros2 topic hz /scan
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`z` lowers speed, `i` forward, `j`/`l` turn, `k` stop. Gazebo keeps the last command, so press `k`, then quit with `Ctrl+C`.

Teleop and navigation both publish `/cmd_vel`: never run them together.

**Restart Terminal 1** after teleop, so the robot and odometry start from the `start` pose.

**Terminal 2: navigation**

```bash
ros2 launch wnav nav.launch.py mode:=pursuit    # baseline, test this first
ros2 launch wnav nav.launch.py                  # RL policy (default)
```

Run one at a time.

**Terminal 3: RViz**

```bash
rviz2 --ros-args -p use_sim_time:=true
```

Set Fixed Frame to `map`. Add RobotModel (topic `/robot_description`), LaserScan (`/scan`) and Path (`/wnav/path`).

**Send a goal:** click *2D Goal Pose* in RViz, or:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 7.2, y: 0.8}}}"
```

Suggested test goals: (7.2, 0.8), (4.9, 1.0), (7.0, 5.0).

## 3. Change the world

Edit `~/wnav_ws/src/wnav/config/warehouse.yaml`:

| Key | Meaning |
|---|---|
| `size` | area in metres |
| `start` | robot x, y, yaw (radians) |
| `shelves` | mapped obstacles `[x, y, size_x, size_y]` |
| `surprise_boxes` | obstacles the planner does not know |

Keep aisles at least 1.3 m wide. Then:

```bash
cd ~/wnav_ws/src/wnav
python3 scripts/make_world.py           # add --no-boxes for a clean world
cd ~/wnav_ws && colcon build && source install/setup.bash
```

Stop and relaunch Terminals 1 and 2.

## 4. Evaluate and train

Use a separate terminal.

```bash
source ~/wnav_rl/bin/activate
cd ~/wnav_ws/src/wnav
env -u PYTHONPATH python scripts/evaluate.py
```

Retrain only if scores are poor, for example after changing the map:

```bash
cp -r models ~/wnav_models_backup_$(date +%F_%H%M)
env -u PYTHONPATH python scripts/train.py --resume --steps 1000000   # continue
env -u PYTHONPATH python scripts/train.py --steps 3000000            # or from scratch (overwrites)
env -u PYTHONPATH python scripts/evaluate.py
deactivate
cd ~/wnav_ws && colcon build && source install/setup.bash
```

`evaluate.py` and `train.py` use `config/warehouse.yaml` and `models/`. If the new policy scores worse, copy the backup back before building.

## 5. Metrics

Each run is appended to `~/wnav_runs.csv`.

| Metric | How to get it |
|---|---|
| Success rate | successful runs ÷ all runs |
| Timeout rate | timeouts ÷ all runs |
| Collision rate | note by watching (not logged) |
| Time to goal | `time_s` |
| Pace | `planned_m / time_s` |
| Path ratio | `driven_m / planned_m` |
| Clearance | about `min_range_m - 0.29` |

A run you abort with `Ctrl+C` is not logged; count it yourself.

## 6. Real QBot (not yet tested)

From the laptop:

```bash
scp -r ~/wnav_ws/src/wnav nvidia@<qbot-ip>:~/ros2_ws/src/
```

On the QBot, build once:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws && colcon build --packages-select wnav && source install/setup.bash
```

Create `~/lab.yaml` from `warehouse.yaml` using measured dimensions. In each QBot terminal, source both setup files above, then:

```bash
# terminal 1
ros2 launch qbot_hardware qbp_mapless_nav_bringup_launch.py localization:=true
# terminal 2
ros2 launch wnav nav.launch.py platform:=hardware map:=$HOME/lab.yaml mode:=pursuit
# terminal 3
ros2 topic echo /wnav/state
```

Before driving:

- Wheels off the ground, box 0.5 m ahead: `/wnav/state` entries 17 and 18 (counting from 0) should be the small ones. Left is about 27, right about 9. If wrong, fix `lidar_yaw` in `config/hardware.yaml` and rebuild.
- Odometry: with no goal sent, push the robot forward 1 m; `/odom` x should rise by about 1.
- Keep `v_max` at 0.2 and have someone ready to stop it.

## 7. Troubleshooting

| Symptom | Action |
|---|---|
| `Package 'wnav' not found` | `colcon build`, then `source ~/.bashrc` |
| Gazebo window black or slow | `headless:=true`, or `export LIBGL_ALWAYS_SOFTWARE=1` |
| `waiting for [...]` | `sec` = no scan, `v` = no odom, `w` = no IMU |
| No path | goal or start within 0.45 m of a wall or shelf |
| Path shown, no motion | `ros2 topic echo /cmd_vel`; check for an obstacle just ahead |
| Robot drifts off path | restart so it begins at the `start` pose |
| Edits have no effect | rebuild, source and relaunch |

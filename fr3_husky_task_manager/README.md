# FR3 joint-data collection

This package schedules collision-checked joint-excitation experiments. The
existing `MoveToJoint` action plans every configuration transition with MoveIt;
the real-time `JointExcitation` action preflights and executes each 1 kHz
reference. The same command supports `left`, `right`, and `dual` controllers.

The controller launch with `use_twin:=true` is the only raw-data writer. It
records robot, command, simulation, synchronization, and trajectory-label
topics into one rosbag. This package deliberately creates no CSV, JSON sidecar,
or second raw dataset. Offline conversion and system identification are run on
the separate computer after the bag is moved manually.

Build from the workspace root:

```bash
colcon build --symlink-install --packages-up-to task_manager \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

Start the robot and digital twin in the first terminal:

```bash
ros2 launch fr3_husky_controller fr3_action_controller.launch.py \
  robot_side:=dual load_mobile:=true load_gripper:=false \
  load_azure:=true load_d435i:=false use_twin:=true
```

Check the selected trajectories without moving the robot:

```bash
ros2 run task_manager collect_joint_data.py \
  --config $(ros2 pkg prefix task_manager)/share/task_manager/config/joint_data_collection.yaml \
  --robot-side dual --trajectory-group all --dry-run
```

Run one short pilot trajectory before the complete experiment:

```bash
ros2 run task_manager collect_joint_data.py \
  --config $(ros2 pkg prefix task_manager)/share/task_manager/config/joint_data_collection.yaml \
  --robot-side dual --trajectory-group pilot
```

After the pilot succeeds, replace `pilot` with `all`. The script refuses to
move unless the MoveIt action, excitation action, synchronization service, and
rosbag metadata subscriber are all present. A failed trajectory stops the run
unless `--continue-on-failure` is specified.

For the final comparison, run the ordinary MoveIt sequence once with the
nominal dynamics YAML installed and once with the identified YAML installed.
Restart the controller launch after changing the YAML so MuJoCo loads the
selected parameters. The condition argument is a label; the exact active YAML
contents are also recorded in the bag.

```bash
ros2 run task_manager run_validation.py \
  --config $(ros2 pkg prefix task_manager)/share/task_manager/config/robot_validation.yaml \
  --robot-side dual --condition nominal

# Replace the dynamics YAML, restart the controller/twin launch, then:
ros2 run task_manager run_validation.py \
  --config $(ros2 pkg prefix task_manager)/share/task_manager/config/robot_validation.yaml \
  --robot-side dual --condition identified
```

Each run synchronizes the digital twin once at READY, then executes the same
sequence without further state resets. The resulting bags are moved manually
to the offline computer for nominal-versus-identified plots and statistics.

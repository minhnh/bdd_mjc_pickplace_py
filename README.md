# bdd_mjc_pickplace_py

ROS 2 Python package for running a fixed MuJoCo pick-place behaviour and integrating it with the BDD execution stack.

## What is included

- `mjc_pickplace_node`: behaviour action server backed by MuJoCo and `mj_kdl_wrapper`
- `launch_mjc_pickplace.yaml`: behaviour-only launch
- `launch_mjc_pickplace_stack.yaml`: coordinator + behaviour launch for test execution
- `models/pickplace.fsm`: local FSM source model
- `bdd_mjc_pickplace_py/fsm_pickplace.py`: local generated FSM module used by the behaviour node

## Prerequisites

- Workspace root: `/home/minh/ws/ros2/jazzy/bdd-test`
- Built workspace with this package and its dependencies available
- MuJoCo assets available through:
  - `mj_kdl_wrapper.menagerie.model_path("kinova_gen3")`
  - bundled table and gripper assets in `thirdparty/mj_kdl_wrapper`

If the Kinova model is not already available in the menagerie cache, fetch it first using the `mj_kdl_wrapper` tooling so it resolves under `~/.cache/mj_kdl_wrapper/menagerie`.

## Build

From the workspace root:

```bash
colcon build --packages-select bdd_mjc_pickplace_py
source install/setup.zsh
```

## Run the behaviour node only

Headless:

```bash
ros2 launch bdd_mjc_pickplace_py launch_mjc_pickplace.yaml
```

With GUI:

```bash
ros2 launch bdd_mjc_pickplace_py launch_mjc_pickplace.yaml gui:=True
```

This starts only the `mjc_pickplace_node` action server.

## Run test execution

Launch the full stack:

```bash
ros2 launch bdd_mjc_pickplace_py launch_mjc_pickplace_stack.yaml
```

With GUI:

```bash
ros2 launch bdd_mjc_pickplace_py launch_mjc_pickplace_stack.yaml gui:=True
```

This starts:

- `bdd_exec_ros2/bdd_coordination_node`
- `bdd_mjc_pickplace_py/mjc_pickplace_node`

By default this stack uses:

- namespace: `/bdd`
- event topic: `/bdd/events`
- behaviour server: `/bdd/mjc_pickplace_server`

## Start the test run

The current coordinator still waits for a `std_msgs/msg/Empty` trigger before it starts executing scenario variants.

Trigger it from another terminal after launching the stack:

```bash
source /home/minh/ws/ros2/jazzy/bdd-test/install/setup.zsh
ros2 topic pub --once /bdd/start std_msgs/msg/Empty '{}'
```

## Useful overrides

Override the graph models file:

```bash
ros2 launch bdd_mjc_pickplace_py launch_mjc_pickplace_stack.yaml \
  graph_models:=/absolute/path/to/models.yaml
```

Override namespace:

```bash
ros2 launch bdd_mjc_pickplace_py launch_mjc_pickplace_stack.yaml ns:=bdd_test
```

If you change the namespace, update the trigger topic accordingly. For example with `ns:=bdd_test`:

```bash
ros2 topic pub --once /bdd_test/start std_msgs/msg/Empty '{}'
```

## Config files

- Behaviour-only config: `config/mjc_pickplace_configs.yaml`
- Full stack config: `config/mjc_pickplace_stack_configs.yaml`

## Notes

- The pick-place scene is fixed in the current implementation.
- The FSM used by this package is copied locally so the behaviour node does not import `bdd_exec_ros2.behaviours.fsm_pickplace`.
- The integrated stack launch still depends on `bdd_exec_ros2` because it launches the coordinator node.

# lucy_calibration

Owns the truth config files under `~/.local/share/lucy`, the config store that reads and writes them (`lucy_calibration.store`), the calibration rules (`lucy_calibration.rules`), the calibration session, and `calibration_node`.

Opening a store (`lucy_calibration.store_paths.open_robot_store`) seeds the truth dir from the robot's `robot_definition.yaml`, and reseeds it, backing up the previous `active.yaml`, when the definition changes (`lucy_calibration.seeding`). `lucy_config_generator` never writes the truth dir.

Depends on `lucy_config_generator` only. `lucy_config_pipeline` depends on this package, never the reverse.

## Layout

| Path | Role |
|------|------|
| `store/` | `ConfigStore` over the truth dir |
| `seeding.py` | seed and reseed from `robot_definition.yaml` |
| `store_paths.py` | `open_robot_store` |
| `rules/` | calibration rules |
| `session/` | calibration session |
| `gate.py`, `identity.py`, `control_lock.py` | gate, arm identity, control lock protocol |
| `firmware_client.py`, `sim_backend.py` | real and simulated servo backends |
| `ros/` | `calibration_node` and its ROS helpers |

## calibration_node

Started by `lucy_config_pipeline`'s launch file, for robots whose package has a `config/hardware/calibration_profile.yaml`; the others just idle.

- `/lucy/calibration/command` (`lucy_msgs/srv/CalibrationCommand`), `/lucy/calibration/status` (latched JSON): the wizard's session.
- `/lucy/hardware_identity` (`lucy_msgs/srv/GetHardwareIdentity`): which arm is connected, and whether it may be driven.
- Calls `/lucy/control_lock` (`lucy_msgs/srv/ControlLock`, served by the client registry): held during a session, and while a real arm isn't identified.

With `real:=true` it reaches the servos only through the host firmware's maintenance socket; with `real:=false` it drives a simulated arm. Every EEPROM change is journaled first to `hardware/.calibration_session.yaml`, so an interrupted session can be restored.

## Core and ros

Everything under `lucy_calibration/` except `ros/` is pure Python: store, rules, session, firmware client, simulated backend, identity, gate, `ControlLock` protocol, `open_robot_store`. It imports no ROS package, `lucy_config_pipeline` or `src`, and `test/test_core_is_ros_free.py` enforces it.

`lucy_calibration/ros/` is the thin ROS layer: the node, the control lock service client, robot root inference and a future wait helper.

The tests run under `colcon test` and with `python3 -m pytest lucy_calibration/test` (the ROS ones skip without rclpy).

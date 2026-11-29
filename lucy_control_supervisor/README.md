# lucy_control_supervisor

Starts and restarts the control stack of a robot: `xacro`, `robot_state_publisher`,
`ros2_control_node`, the host bridges and the controller spawner. Restart on demand
through `/lucy_control/restart` (`std_srvs/Trigger`).

## Architecture

| Module | Role |
|---|---|
| `state_machine.py` | Pure state machine (`State`, `Event`, `plan_for`, `StateMachine`). |
| `stack_steps.py` | Side effects (`StackRunner`): xacro, children, spawner. |
| `state_file.py` | State file (atomic JSON). |
| `supervisor_node.py` | The glue: a 0.1 s tick, a one-thread worker, the services and topics. |

Only the tick dispatches events to the machine. The worker runs what blocks (`_cfg`
with `ensure_generated`, xacro, terminating the children) and only returns results.
No callback sleeps, so `/lucy/active_client` (torque) stays responsive during a restart.

## States

`STOPPED`, `PREPARING`, `STARTING_RSP`, `STARTING_CM`, `STARTING_BRIDGES`, `SPAWNING`,
`WAITING_SIM_CONTROLLERS`, `READY`, `AWAITING_CALIBRATION`, `STOPPING`, `FAULT`.

| Path | Plan (then terminal state) |
|---|---|
| real | RSP, CM, BRIDGES, SPAWNING, then `READY` |
| mock (`use_mock_hardware`) | RSP, CM, SPAWNING, then `READY` |
| real, not calibrated | RSP (+ BRIDGES if `bridge_when_uncalibrated`), then `AWAITING_CALIBRATION` |
| sim (`use_gazebo_sim`) | RSP, WAITING_SIM_CONTROLLERS, then `READY` |
| `gazebo_only` | WAITING_SIM_CONTROLLERS, then `READY` |

`RESTART` is accepted in `READY`, `AWAITING_CALIBRATION`, `FAULT`, `STOPPED` and refused
elsewhere. A failure (step error, timeout, dead child) goes to `STOPPING`, then `FAULT`
with the reason. A foreign `controller_manager` found in `PREPARING` goes straight to
`FAULT`. Children (RSP, CM, bridges) are watched in the startup steps, in `READY` and in
`AWAITING_CALIBRATION`: a dead one gives `CHILD_DIED`, `STOPPING`, then `FAULT` with the
reason `<name> exited with code X: <last log line>`. On the
sim paths the controller manager belongs to gz_ros2_control and is not watched; our RSP is.

Deadlines: 60 s for `/robot_description` and for `list_controllers` of our CM
(`READY_TIMEOUT_S`), 60 s + 30 s per extra controller + 10 s for the spawner, 2 s of
discovery settle before the foreign-CM check, 2 s for the torque publishers match,
60 s for Gazebo to report an active controller (`SIM_CONTROLLERS_TIMEOUT_S`; polled at
most once a second through `/controller_manager/list_controllers`).

## State file and topic

`LUCY_CONTROL_STATE_FILE` (default `<tmp>/lucy_control_state.<uid>`) is rewritten
atomically (temp file and `os.replace`) on every transition, and the same JSON is
published on `/lucy_control/state` (`std_msgs/String`, transient local):

```json
{"state": "SPAWNING", "index": 3, "total": 4, "label": "Activating controllers",
 "plan": ["Building robot model", "..."], "reason": "", "supervisor_pid": 123,
 "cm_pid": 456, "active": 0, "seq": 7, "stamp": 1780000000.0}
```

`index` is the 1-based position in the plan (0 in `PREPARING` and `STOPPING`, equal to
`total` once settled). `reason` is the failure for `FAULT`, the calibration text for
`AWAITING_CALIBRATION`. Both files are removed when the node exits.

Extra fields: `degraded` (bool), `recover_attempt` and `recover_at` (see below). `reason`
also carries the degradation text while `degraded` is true.

## Degradation (READY, real and mock paths)

Every 5 s (`DEGRADED_POLL_S`) the tick calls `list_controllers` asynchronously. If fewer
controllers are active than were spawned, the state stays `READY` but the state file and
topic get `"degraded": true` and `"reason": "2/3 controllers active: inactive x, y"`. It goes
back to `false` once they are all active again. The file and topic are rewritten only when the
degraded status or reason changes; `seq` counts transitions only, so it is **not** bumped
(`stamp` is). Leaving `READY` clears the flag.

## Automatic recovery

`auto_recover` (default `false`: a real robot is never relaunched unattended) and
`auto_recover_max` (default 3). When on, a `FAULT` restarts the stack through the normal
restart flow (`RESTART`, `STOPPING`, `PREPARING`...) after a backoff of 2, 4 then 8 s
(`2 * 2**k`), at most `auto_recover_max` times, then stays in `FAULT`. The backoff is a
deadline checked by the tick, never a sleep. While waiting, the state file has
`"recover_attempt"` (number of the upcoming attempt, from 1) and `"recover_at"` (epoch
seconds of the retry); otherwise `0` and `null`. The counter resets after 60 s continuously in
`READY` and on any human `Trigger`. A `Trigger` during the backoff works as usual and cancels
the pending attempt. A `FOREIGN_CM` fault is **never** recovered: another stack owns the
joints, so it needs a human decision.

## Trigger `/lucy_control/restart`

Synchronous: it answers when the stack reaches `READY`, `AWAITING_CALIBRATION` or `FAULT`
(`success` is false only for `FAULT`). During a transition it answers
`restart already in progress`. Messages: `control stack restarted.` (plus a Gazebo note
in sim), the `calibration requise: ...` text, or the failure reason.

## Parameters

`urdf_path`, `base_path`, `controllers_yaml`, `ros2_control_file`, `config_dir`,
`package_root`, `use_gazebo_sim`, `use_mock_hardware`, `gazebo_only`, `autostart`
(restart from a one-shot timer), `bridge_when_uncalibrated`, `auto_recover`, `auto_recover_max`.

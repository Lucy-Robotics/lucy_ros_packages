# lucy_config_pipeline

> Architecture (system): [`docs/architecture/overview.md`](../../../docs/architecture/overview.md).  
> Package charts: [`docs/architecture/pipeline_shm.md`](../docs/architecture/pipeline_shm.md).

Service/action layer for the hardware config workflow.

- Config store operations on the robot's hardware directory (`active.yaml`, `configs/*.yaml`,
  backups; see [Where the config lives](#where-the-config-lives))
- Validation (schema + URDF cross-check)
- `ConfigurePipeline` action phases: **validate → generate → build → flash → reload**

### Layout

- `lucy_config_pipeline/core/`: pure Python, no ROS import. `core/pipeline/` holds the phases (validate, generate, build, flash), `core/validation.py` the schema and URDF checks.
- `lucy_config_pipeline/ros/`: the nodes (config services, client registry, robot select, power monitor) and the `ConfigurePipeline` action server, which only adapts ROS types to the core.

`core.pipeline.execute.run_pipeline(request, *, paths, config_store, progress, reload, wait_uptime, build_timeout_seconds, log_error)` runs the phases and returns a `PipelineResult`. `request` is a `PipelineRequest`, `paths` a `PipelinePaths`, and `progress`, `reload`, `wait_uptime` and `log_error` are callbacks, so it runs without rclpy.

The config store (`ConfigStore`) comes from `lucy_calibration`, which owns the truth dir and its seeding. This package depends on `lucy_calibration`, which depends on `lucy_config_generator`.

### Phases

| # | Phase | Always runs? | What it does |
|---|-------|--------------|--------------|
| 1 | **VALIDATE** | yes | schema + URDF cross-check on the YAML |
| 2 | **GENERATE** | **yes - including `simulation_only`** | runs `lucy_config_generator` and installs the resulting `<robot>_ros2_control.xacro`, `controllers.yaml` and `joint_limits.yaml` (calibrated robots) into the robot's cache directory (`~/.cache/lucy/robots/<robot_package>/generated/`), so URDF limits and joint topology are up to date even when no firmware build runs. The robot package is never written to |
| 3 | **BUILD** | skipped in `simulation_only` / `build_only=false` | Cargo build (`thumbv6m-none-eabi`) + `elf2uf2-rs` per selected board |
| 4 | **FLASH** | skipped in `simulation_only` / `build_only=true` | `picotool load` (no sudo by default) per board (see below) |
| 5 | **RELOAD** | yes | calls `/lucy_control/restart` so `robot_state_publisher` + `ros2_control` re-read URDF + controller YAML; Gazebo topology changes still require a relaunch |

Decoupling **GENERATE** from **BUILD** is what lets the LCP "SIMULATION ONLY" toggle update URDF limits and ros2_control wiring without a firmware build.

## Flash phase (RP2040)

After a successful build, each selected board with a non-empty `serial_id` is flashed using:

- `picotool load <uf2> -x -f --ser <serial_id>` - **no sudo by default**.
  `-x` executes the image after load (required when flashing from BOOTSEL so the
  board leaves RPI-RP2 and enumerates CDC). Install USB access once via
  `pixi run firmware-setup` (udev + optional passwordless sudoers). Force sudo
  only if needed: `LUCY_PIPELINE_FLASH_USE_SUDO=1` (uses `sudo -n`).
- Firmware uses Raspberry Pi USB VID ``0x2e8a`` with a picotool Reset
  interface so **reflash does not need BOOTSEL** (`picotool load -x -f --ser …`).
  Boards still on legacy Custom VID ``16c0`` need **one** BOOTSEL flash to
  upgrade, then subsequent flashes are hands-free.
- **`serial_id` in YAML is only ever the Pico flash unique id** (same as `picotool info`
  `flash id`, e.g. `E6617C93E3858429`), never a USB adapter's (see `calibration.adapter_serial`). Firmware exposes that string as the USB
  CDC serial; flash success is **not** “picotool printed 100%” alone.
- Optional pause after load (default **2 s**, env `LUCY_PIPELINE_FLASH_POST_LOAD_DELAY_SEC`,
  set `0` to disable) before polling USB.
- Wait (default **30 s**, env `LUCY_PIPELINE_FLASH_WAIT_SEC`) until USB CDC whose
  by-id / port metadata contains `serial_id` reappears.
- Verify the board answers a link health read (up to **30 s**,
  env `LUCY_PIPELINE_FLASH_UPTIME_WAIT_SEC`).

Shell aliases must use a **full path** to the `.uf2` or **`cd`** to the firmware `build/` directory first.

### Pico USB access (no interactive sudo during flash)

Run once (prompts for your password during setup only):

```bash
pixi run firmware-setup
# or explicitly:
python scripts/install_pico_usb_access.py
```

That installs (Linux):

1. **udev** rules (`/etc/udev/rules.d/99-lucy-pico.rules`) for vendors `2e8a`
   (Pico BOOTSEL) and `16c0` (Lucy Custom Servo2040 CDC) so `picotool` and
   `ttyACM*` are usable without root.
2. **dialout** membership when that group exists (log out/in afterward).
3. Optional **passwordless sudoers** for the `picotool` on your `PATH` (fallback;
   pipeline prefers non-sudo).

On Windows / macOS the same Python entrypoint documents local tooling (no udev);
pipeline flash already runs `picotool` without sudo there.

Then check:

```bash
# Pico in BOOTSEL:
picotool info -a
# After firmware is running:
ls /dev/serial/by-id/
```

NixOS / read-only `/etc`: the installer writes the same rules to
**`/run/udev/rules.d/99-lucy-pico.rules`** (tmpfs - lasts until reboot). No
`configuration.nix` change required; re-run `python scripts/install_pico_usb_access.py`
after reboot (one sudo). Optional persistent Nix snippet is printed by the script
if you later want `services.udev.extraRules`.

Env: `LUCY_PIPELINE_FLASH_TIMEOUT_SEC` (default **120**) caps each `picotool …` subprocess.
`LUCY_FIRMWARE_SETUP_SKIP_UDEV=1` skips udev during firmware-setup (CI).
`LUCY_FIRMWARE_SETUP_INSTALL_UDEV=1` forces udev install in non-interactive shells.

## Services

- `config/list` (`lucy_msgs/srv/ListConfigs`)
- `config/get` (`lucy_msgs/srv/GetConfig`)
- `config/save` (`lucy_msgs/srv/SaveConfig`)
- `config/activate` (`lucy_msgs/srv/ActivateConfig`)
- `config/delete` (`lucy_msgs/srv/DeleteConfig`)

## Action

- `configure_pipeline` (`lucy_msgs/action/ConfigurePipeline`)

## Launch

```bash
ros2 launch lucy_config_pipeline config_pipeline.launch.py robot_package:=thais_urdf
```

Optional: pass `config_dir:=/abs/path/to/hardware` to use another hardware directory.

## Where the config lives

The pipeline never writes to the robot package. Three places, three roles:

| Role | Where | Content |
|------|-------|---------|
| **Definition** (read-only, versioned) | robot package `config/robot_definition.yaml` | boards, actuators, pins, servo types, cameras, firmware, `generated_files`. **No** physical limits (`offset`, `limit_min`, `limit_max`, `default`) |
| **Source of truth** (user data, back it up) | `<data>/robots/<robot_package>/hardware/` | `active.yaml` (definition + calibration + `definition:` and `meta:` blocks), `configs/`, `backups/`, `adapter_bindings.yaml`, `.calibration_session.yaml` |
| **Derived** (safe to delete) | `<cache>/robots/<robot_package>/` | `generated/`: `<robot>_ros2_control.xacro`, `controllers.yaml`, `joint_limits.yaml`, `gazebo.xacro`, `gazebo_bridge.yaml`, `.stamp`; `firmware/`: per-board config |

`<data>` is `$LUCY_DATA_DIR`, else `$XDG_DATA_HOME/lucy`, else `~/.local/share/lucy`.
`<cache>` is `$LUCY_CACHE_DIR`, else `$XDG_CACHE_HOME/lucy`, else `~/.cache/lucy`.
`$LUCY_CONFIG_DIR` (or the `config_dir` launch argument) replaces `hardware/` outright; its
derived files then go to `<cache>/custom/<hash>/`. `lucy.launch.py` exports `LUCY_CONFIG_DIR`
for every node it starts. The resolution lives in `lucy_config_generator.data_dir`.

- **Seeding**: when `active.yaml` is missing, it is written from the robot definition, stamped
  `definition: {package, hash}`. `configs/default.yaml` always follows the definition. When the
  definition changes (its hash no longer matches), `active.yaml` is backed up to `backups/` and
  reseeded, without merging: recalibrate.
- **Every launch** (`lucy.launch.py`, the robots' `control` / `gazebo` launches) calls
  `ensure_generated()`: it regenerates `<cache>/.../generated/` only when `active.yaml` (minus
  `meta:`), the package or the generator changed, then passes `ros2_control_dir:=` and
  `joint_limits_file:=` to the robot's xacro. Without `ros2_control_dir` the xacro is the bare
  description (joint preview, tests).
- **Uncalibrated real robot**: until every enabled actuator has its four physical limits, the
  control supervisor starts `robot_state_publisher` only, plus the firmware bridge (torque off)
  for robots whose `control.launch.py` sets `bridge_when_uncalibrated:=true` (SO-ARM101, for the
  calibration wizard). Its restart answer starts with `calibration requise`. Mock and Gazebo
  start with placeholder limits. The panel's editor lists the actuators still missing limits.
- **Start over**: `rm -r ~/.local/share/lucy/robots/<robot_package>`, then recalibrate.
  `rm -r ~/.cache/lucy` is always safe. Configs from before this layout are not migrated.

## Calibration

The calibration wizard and arm identification run in `calibration_node`, owned by `lucy_calibration`. The launch file starts it next to the pipeline nodes.

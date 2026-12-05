# lucy_calibration

Owns the truth config files under `~/.local/share/lucy`, the config store that reads and writes them (`lucy_calibration.store`), the calibration rules (`lucy_calibration.rules`), and, in following steps, the session and node.

Depends on `lucy_config_generator` only. `lucy_config_pipeline` depends on this package, never the reverse.

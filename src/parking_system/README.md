# parking_system

Parking system package migrated from `seame_simulation/src/lab_test/scripts`.

## Nodes

- `sequential_drive.py`
- `parking_orchestrator.py`
- `vehicle_detector.py`
- `legacy_command_to_ackermann.py` (real-car profile only)

## Launch

Simulation profile:

```bash
ros2 launch parking_system parking_system.launch.py use_sim_topics:=true
```

Real-car profile:

```bash
ros2 launch parking_system parking_system.launch.py
```

Simulation localization/nav2 helper launch:

```bash
ros2 launch parking_system localization.launch.py
```

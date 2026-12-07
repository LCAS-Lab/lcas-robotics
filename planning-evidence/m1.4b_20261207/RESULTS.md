# M1.4b — TOTG Qualification

Date: December 7, 2026
Platform: Jetson AGX Orin 64 GB
Architecture: ARM64
ROS: Humble

## Results

- Build: PASS
- OMPL RRTConnect: PASS
- TOTG: PASS
- CSV export: PASS
- Physical robot commands: None

## Measurements

- OMPL planning time: 1964.72 ms
- Geometric waypoints: 35
- Validated geometric states: 103
- Retiming computation: 18.1631 ms
- Trajectory duration: 10.5 s
- Timed waypoints: 212
- Validated retimed states: 212
- Peak velocity: 0.1 rad/s
- Peak acceleration: 0.2 rad/s^2

## Limitations

- Conservative mock-planning limits.
- Controller interpolation not verified.
- MoveGroup production pipeline integration not verified.
- No physical robot execution.

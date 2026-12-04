# Historical functional qualification — December 3, 2026

Reported in the project handoff, not re-executed by this repository.

| Metric | Reported result |
|---|---|
| Individual joint tests | 6/6 |
| Independent RTDE feedback | approximately 200 Hz |
| Configured controller update | 200 Hz |
| Measured ROS joint states | approximately 154 Hz |
| Controller state publication | approximately 77 Hz |
| Maximum endpoint error | 0.00224 degrees |
| Maximum dynamic tracking error | 1.304 degrees |
| Mean effective tracking delay | 91.1 ms at 0.2 Hz |
| Mean amplitude reproduction | 99.96% |

Delay origins are unresolved. Hard real-time operation, coordinated multi-joint motion and comprehensive safety qualification were not demonstrated. The standalone candidate has subsequently passed mock functional regression, but is not yet physically qualified. Package discovery and dynamic linkage checks do not establish motion equivalence; mock and operator-approved physical regression tests are required before physical motion.

## December 4, 2026 — reconstructed candidate, manual functional test

Operator-provided terminal evidence on Jetson, repository revision `087083d`:

- Candidate image ID: `sha256:95f69acd8b2b397b75cc612c7ae1aef069e9d1b93aaeece27dbd806d5e2588e9` (before any CLI dependency change).
- Build: 239.3 s; four ROS packages discovered; SDK resolved at `/opt/aubo-sdk/lib/libaubo_sdk.so`; no missing libraries reported.
- Active `mock_components/GenericSystem` confirmed by controller manager service. All 12 command and 12 state interfaces available; configured update rate 200 Hz.
- Both joint state broadcaster and joint trajectory controller active. Six position interfaces claimed. FollowJointTrajectory action available.
- Manual four-second J1 goal of 0.1 rad, other five joints zero: accepted, SUCCEEDED, error_code=0. Final positions matched target at printed precision, velocities all zero.
- Observations: `ros2controlcli` absent, one lost-message notice on each sampled CLI echo, effort NaN (not provided), FIFO RT scheduling unavailable, deprecated direct robot-description parameter. No timing distribution or physical motion tested.

The manual mock functional test passed. The automated mock regression subsequently passed; physical regression of this image is pending. No hard real-time or physical tracking claim follows from mock position mirroring.

## December 4, 2026 — automated mock regression

- Repository revision: `c7df19c`.
- Automated mock trajectory regression: PASS.
- Active mock hardware and 12 command + 12 state interfaces verified.
- Both controllers active.
- FollowJointTrajectory action succeeded.
- J1 target and final position: 0.1 rad.
- Other joints remained at zero.
- Graceful shutdown confirmed.
- Results based on operator-provided handoff evidence.
- Candidate image identity reconfirmed at repository revision `116bdc1`:
  `sha256:95f69acd8b2b397b75cc612c7ae1aef069e9d1b93aaeece27dbd806d5e2588e9`.

Physical hardware regression and real-time qualification remain pending.

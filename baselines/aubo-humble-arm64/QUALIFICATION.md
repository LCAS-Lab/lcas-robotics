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

Delay origins are unresolved. Hard real-time operation, coordinated multi-joint motion and comprehensive safety qualification were not demonstrated. The standalone candidate is not yet qualified. Package discovery and dynamic linkage checks do not establish motion equivalence; mock and operator-approved physical regression tests are required before physical motion.

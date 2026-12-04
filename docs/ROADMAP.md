# Qualification roadmap

M0 — Integration backbone (current): repository structure, dependency policy, pinned manifests, host inventory, and staged Docker build scripts.

M1 — Isaac ROS environment: verify JetPack/L4T compatibility, official foundation, custom layer, ROS package availability and GPU runtime; capture image and package evidence.

M2 — Vendor underlay: import the qualified AUBO commit, validate SDK compatibility, selectively build, repeat mock and driver qualification. Verify i10 URDF/SRDF, joint limits, kinematics and self-collision configuration.

M3 — LCAS overlay: minimal bring-up and MoveIt configuration packages; independent builds; mock trajectory execution.

M4 — Motion planning: OMPL baseline, Cartesian planning, coordinated motion and cuMotion evaluation; physical execution only after mock and operator gates.

M5 — Online motion control: command replacement, timeouts, arbitration, Servo compatibility, tracking response and jitter. No hard real-time claims without evidence.

M6 — Perception-driven manipulation and research interfaces: GPU perception, visual servoing, simulation/hardware parity, MPC/MPPI and learning-based approaches.

Each milestone must record its configuration, test results and unresolved limitations before proceeding. Public baseline code and unpublished research must remain separate.

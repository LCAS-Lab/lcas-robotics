# Architecture and dependency policy

```text
LCAS overlay (lcas_ws)
        |
        v
Vendor underlay (vendor_ws)
        |
        v
Isaac ROS Docker foundation / ROS 2 Humble
```

All workspaces can run inside the same container. Source ownership and build lifecycles remain separate. Vendor packages must not depend on LCAS packages.

## Dependency policy

Prefer official binary packages; use pinned upstream source when needed. Extend through public ROS interfaces, plugins, launch files, and independently named configuration packages. Fork external sources only for a demonstrated technical requirement. No Git submodules at the integration repository level; honor vendor-internal submodules and licenses.

Manifests define source revisions; build outputs and vendor checkouts are excluded from Git. Record image digests, installed package versions, SDK checksums and qualification evidence for each released environment.

## Workspace lifecycle (future vendor integration)

Build the vendor underlay from a clean ROS foundation using a selective package list; avoid building unrelated NVIDIA or simulator packages. In a fresh shell, source /opt/ros/humble/setup.bash and vendor_ws/install/local_setup.bash before building lcas_ws with colcon. At runtime source the LCAS overlay last. Do not override vendor packages without checking downstream ABI/API compatibility.

## Runtime separation

Default development and smoke checks have no external network. Physical driver activation, command streaming, RViz/camera access, and host networking will be explicit future profiles. The existing qualified AUBO source and Docker baseline remain untouched. Global planning and online control must have explicit command arbitration before hardware testing.

Related independent repositories: [AUBO driver](https://github.com/LCAS-Lab/aubo_ros2_driver), [Python diagnostics](https://github.com/LCAS-Lab/lcas-aubo-interface), [simulation](https://github.com/LCAS-Lab/lcas-robot-sim).

## Regression source ownership

The root `tests/` directory owns the regression registry, orchestration, and
standalone test code. ROS C++ regression sources stay with their package in
`test/` and are built with the same colcon overlay. Runtime launch guards
and user-facing control tools remain in their ROS package. `experiments/`
contains research analysis and extended experiments; `qualification/` retains
reviewed evidence; generated outputs are ignored by Git. See [tests](../tests/README.md).

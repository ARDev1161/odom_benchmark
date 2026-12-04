# Extended M11 platform selection

Owner requested two additional locomotion classes on 2026-12-01. Selected candidates are documented, not accepted simulator implementations.

| Platform | Motion | Planned nominal cells (12 routes × 5 seeds) |
|---|---|---:|
| TurtleBot3 | differential | 60 |
| Jackal | skid steer | 60 |
| Ridgeback | mecanum | 60 |
| X500 | aerial SE(3) | 60 |
| Unitree Go2 | quadruped (#47) | 60 |
| [LimX TRON1 WF_TRON1A](tron1/README.md) | wheeled biped / dynamic balance | 60 |
| [Hexapod ROS 2](hexapod/README.md) | six legs / tripod gait | 60 |

Original M11 240 nominal cells remain independent acceptance gate; extended target 420 nominal cells plus separate sensor variants (e.g. TB3 downward camera). Fault replay and compatible ablation counts are additional. No claim that all seven are runnable. New platforms require asset/controller/license verification, actual headless bring-up, validated physical source inventory and common route compatibility before adding active profiles. Do not expand current route_matrix.py to advertise unsupported captures. No new production core changes. Related research: [AMR E1.3](https://github.com/ARDev1161/amr_architecture/pull/4).

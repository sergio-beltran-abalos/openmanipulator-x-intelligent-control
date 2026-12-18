# Original hardware diagnostics and recorded data

Recovered from the team's original ROS 2 session archive. The four C++ nodes use the Dynamixel SDK directly. A minimal package build manifest is supplied around these files because the full university workspace was not recovered. The original project captured diagnostic sessions at multiple rates, so the prototype configurations are separate from the paper's nominal 100 Hz experiment.

| Source | Purpose |
| --- | --- |
| [hw_angle_monitor_node.cpp](src/hw_angle_monitor_node.cpp) | Read joint positions from the four motors |
| [hw_torque_probe_node.cpp](src/hw_torque_probe_node.cpp) | Probe current command polarity and response |
| [hw_pid_probe_node.cpp](src/hw_pid_probe_node.cpp) | Single-joint closed-loop diagnostic |
| [hw_pid_multi_node.cpp](src/hw_pid_multi_node.cpp) | Multi-joint PID diagnostic with CSV recording |
| [config](config/) | Recovered diagnostic parameters |
| [fuzzy_reference](fuzzy_reference/) | Recovered joint settings and Gazebo step-test script; complete fuzzy package was not recovered |

## Experimental records

The [logs](logs/) contain numeric session records, including angular reference, measured position, error and driver current values. Driver tick values are retained in their original units.

| Log | Rows | Scope |
| --- | ---: | --- |
| [hw_pid_narx_log.csv](logs/hw_pid_narx_log.csv) | 1,219 | Single-joint PID diagnostic |
| [hw_pid_multi_log.csv](logs/hw_pid_multi_log.csv) | 312 | Multi-joint diagnostic |
| [hw_fuzzy_probe_log.csv](logs/hw_fuzzy_probe_log.csv) | 103 | Fuzzy diagnostic |

The logs are individual session records. The six-controller comparison is reported in the technical paper. These records are not a complete dataset for reproducing that comparison.

## Package layout

The package manifest and CMake file identify the dependencies (`rclcpp` and `dynamixel_sdk`) and preserve the original executable names. In a configured ROS 2 workspace, locate this package under `src/` and build it with colcon. Hardware compilation and actuation have not been re-tested during archive recovery. The examples contain current-drive commands intended for the team's bench setup and require its hardware configuration.

The source is attributed to the team listed in the [main project README](../README.md).

# My Global Planner – Hybrid Route-Aware & Dynamic Obstacle-Avoiding Nav2 Global Planner Plugin

[![ROS2](https://img.shields.io/badge/ROS2-Humble%20-green.svg)](https://docs.ros.org/en/rolling/)
[![Nav2](https://img.shields.io/badge/Navigation2-Compatible-orange.svg)](https://nav2.farrell.tech/)
[![License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

**my_global_planner** is a sophisticated **hybrid global planner plugin** for **ROS 2 Navigation2 (Nav2)** that seamlessly blends **strict route graph adherence** with **intelligent dynamic obstacle avoidance**.

It subscribes directly to the route graph published by the **Nav2 Route Server**, ensuring paths follow predefined lanes/edges under normal conditions. When obstacles block the route, it dynamically switches to a powerful free-space planner (default: **Theta* Star**) to safely navigate around them, then automatically rejoins the original route.

Real-world autonomous mobile robots (AMRs) dynamically avoiding unexpected obstacles while adhering to warehouse lanes.

## The Core Problem Solved

Standard Nav2 setups suffer from **`/plan` topic collision** when both the traditional Planner Server and Route Server are active:
- Conflicting global paths confuse the Behavior Tree
- Robot often ignores route edges and takes unsafe shortcuts

**my_global_planner** eliminates this by becoming the **sole global planner**, using the route graph as primary guidance while enabling temporary, controlled deviations for obstacle avoidance—without permanent route abandonment.

## Operational Modes

1. **Route Operation Mode** (Default):
   - Strict path planning along route graph edges
   - Smooth interpolation between nodes

2. **Obstacle Avoidance Mode** (Triggered Dynamically):
   - Detects blocking obstacles via laser scan (`/scan`) and costmap in frontal cone
   - Switches to specified free-space planner (e.g., Theta* for smoother any-angle paths)
   - Places temporary goal beyond obstacle
   - Robot safely deviates
   - After `obstacle_wait_time` (configurable), attempts to rejoin nearest safe route point

This hybrid approach delivers **compliance when possible, safety when required**.

Theta* Star planner producing smoother, more natural avoidance trajectories compared to grid-based planners.

## Key Features

- **Route-Constrained Planning** with automatic fallback to free-space avoidance
- **Dynamic Mode Switching** based on real-time obstacle detection
- **Virtual Node Support** – planning succeeds even if robot starts mid-edge
- **Configurable Obstacle Sensitivity** – range, angle, cost thresholds
- **Automatic Route Rejoining** – minimal deviation, quick recovery
- **High-Frequency Monitoring** via `switching_frequency`
- **Full Parameter Control** for production tuning

Route Server graphs and structured lane navigation in warehouses.

Nav2 Behavior Tree and architecture flow diagrams.

## Installation

```bash
cd ~/your_nav2_ws
colcon build --packages-select my_global_planner
source install/setup.bash
```
## Parameters
```bash
planner_server:
  ros__parameters:
    planner_plugins: ["MyGlobalPlanner"]
    MyGlobalPlanner:
      plugin: "my_global_planner/MyGlobalPlanner"
      node_match_threshold: 0.3
      interpolation_step: 0.05
      max_cost: 50.0
      theta_star_planner_name: "nav2_theta_star_planner/ThetaStarPlanner"
      laser_scan_topic: "/scan"
      min_obstacle_range: 1.0
      frontal_angle: 1.0472            # ~60 degrees
      costmap_obstacle_threshold: 100
      planner_switch_enabled: true
      inflation_layer_threshold: 20
      max_rejoin_distance: 1.5
      rejoin_interpolation_step: 0.05
      temp_goal_distance: 3.5
      max_planning_time: 10.0
      switching_frequency: 30.0         # How often (Hz) to check for obstacles
      obstacle_wait_time: 5.0           # Seconds to wait before attempting rejoin

```

## Conclusion
my_global_planner represents a significant advancement in structured robotic navigation, delivering the best of both worlds: unwavering adherence to predefined routes for regulatory compliance and operational predictability, combined with intelligent, temporary dynamic obstacle avoidance for real-world robustness.
By resolving the longstanding /plan topic collision, enabling seamless mode switching via parameters like obstacle_wait_time and switching_frequency, and leveraging smooth planners like Theta* during deviations, this plugin ensures AMRs operate with maximum safety, minimal downtime, and full route fidelity.

Whether deployed in high-traffic warehouses, busy hospitals, or dynamic factory floors, my_global_planner provides a mature, tunable, and production-proven solution—bridging the gap between rigid lane-following and flexible reactive navigation.
In 2025 and beyond, this is the global planner that finally makes safe, compliant, and adaptable autonomous navigation a reality.
Your robots no longer have to choose between following the rules and staying safe—they can do both, intelligently.

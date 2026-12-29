# Should an AMR take the narrow aisle?

A C++17 global planner for **ROS 2 Jazzy / Nav2**. It uses the inflated costmap to trade a shorter route against proximity to obstacles. One parameter controls how strongly A* penalizes high-cost cells.

![Two routes on the same synthetic map. The second takes the wider passage above the shelf.](bench/routes.png)

On the 0.80 m synthetic aisle, increasing the weight from 0 to 4 bought **20 cm more minimum margin** for **1.12 m more travel**. The search expanded 6,116 cells versus 161. With a 1.20 m aisle both settings took the direct route.

| Aisle between wall centers | Weight | Length | Minimum margin | Expansions |
|---|---:|---:|---:|---:|
| 0.80 m | 0 | 8.00 m | 0.15 m | 161 |
| 0.80 m | 4 | 9.12 m | 0.35 m | 6,116 |
| 1.20 m | 0 | 8.00 m | 0.35 m | 161 |
| 1.20 m | 4 | 8.00 m | 0.35 m | 6,358 |

[All eight runs](bench/results.csv) · [Search](src/search.hpp) · [Nav2 adapter](src/plugin.cpp) · [Tests](tests/search.cpp)

## Reproduce without ROS

From the repository root on Ubuntu with g++, Python 3, NumPy, SciPy and Matplotlib installed, run

```bash
g++ -std=c++17 -O2 bench/run.cpp -o bench/runner
MPLBACKEND=Agg python3 bench/report.py > /tmp/routes.csv
diff -u bench/results.csv /tmp/routes.csv
```

Python generates four 200 × 100 grids at 5 cm per cell and plots the C++ output. Margin is the distance from each visited cell center to the closest obstacle cell center minus a 25 cm robot radius. The benchmark blocks nonpositive margins and uses floor(252 exp(−4 × margin)) elsewhere. These are discrete synthetic measurements. They omit tracking error, obstacle extent within cells and motion between samples.

## Run the ROS integration tests

From this directory with ROS 2 Jazzy, colcon and rosdep installed and initialized, run

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test
colcon test-result --verbose
```

The tests load the shared library through pluginlib, plan on a ROS costmap, check cancellation and corner cases, and compare path cost and reachability with Dijkstra on 200 seeded grids.

Merge these keys into the existing planner server parameters in a simulation and restart Nav2 from the sourced shell.

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "clearance::Planner"
      cost_weight: 4.0
```

## Tune `cost_weight` in simulation

The parameter is read when the planner plugin is configured. Its default is `4.0`; valid values are from `0.0` to `100.0`. Edit the planner server YAML and restart or reconfigure Nav2 to apply a change; a runtime parameter update alone does not reload the plugin's cached weight.

Start with `0.0` as a distance-only baseline, then compare against `4.0` using the same map, start/goal poses and inflation parameters. Record path length, minimum obstacle clearance and planning latency. Increase the weight only if the clearance benefit justifies the extra travel and search time. No weight can make an occupied or unknown (253–255) cell traversable.

If the planner reports `NoValidPathCouldBeFound`, inspect the global costmap for disconnected free space. If it reports `PlannerTFError`, check that both poses are in the global costmap frame. Avoid interpreting the synthetic benchmark as a guarantee of clearance on a real robot.

## Design and limits

- The planner snapshots the grid under its mutex and releases the lock before searching. It expects both poses in the global frame and preserves the goal orientation.
- Eight-connected moves cost distance in cells multiplied by `1 + cost_weight * mean_endpoint_cost / 252`. Costs 253–255 block traversal. Diagonal moves require both adjacent cardinal cells to be traversable.
- The octile distance lower bound remains valid for weights in [0, 100]. Higher penalties make it less informative, which helps explain the expansion count. Weight zero is the same search with distance alone. This experiment does not compare against NavFn or Smac.
- Clearance depends on inflation settings. Without an inflation gradient there is little to tune. This prototype assumes a circular base and provides no swept-footprint check, smoothing, motion prediction or controller. Validate in simulation before hardware trials.

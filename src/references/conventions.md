# Pawy — Coding Conventions

These conventions are mandatory for all production code in this workspace.

## Naming Conventions

| Element | Convention | Example |
|---------|-----------|---------|
| Python modules | `snake_case.py` | `scan_merger.py` |
| Launch files | `name.launch.xml` / `name.launch.py` | |
| URDF/Xacro | `snake_case.xacro` | `sweeper.xacro`, `macros.xacro` |
| Configuration | `snake_case.yaml` | `nav2_params.yaml`, `ekf_config.yaml` |
| Package manifests | `package.xml`, `setup.py`, `setup.cfg`, `CMakeLists.txt` | |
| ROS2 Nodes | `function-node.py` / `function-node.cpp` | `video_capture_publisher.cpp`, `camera_lifecycle.cpp` |
| Topics | `/snake_case` | `/image_raw` |
| Classes | `PascalCase` | `ArmHardwareInterface`, `PathPlanner` |
| Functions & Variables | `snake_case` | `void process_scan()`, `int velocity_limit`, `def process_scan()` |
| C++ constants | `kPascalCase` | `kMaxRetries` |
| Python constants | `UPPER_CASE` | `MAX_RETRIES` |
| Msg/Srv/Action types | `PascalCase` | `PoseStamped`, `NavigateToPose` |
| CMake functions | `snake_case()` | `find_package()`, `ament_package()` |

## Style Conventions

- **Python / C++**: 4-space indentation
- **XML / YAML / CMakeLists.txt**: 2-space indentation

## C++ Conventions

### Memory Management & Lifecycle

- Always use `std::make_shared<T>` when creating shared pointers. **Never** use `new` directly.
- When passing callbacks to timers or subscriptions, use `std::bind` or lambdas, capturing `this` or `shared_from_this()`.

### Logging

- Use `RCLCPP_<LEVEL>` macros (e.g., `RCLCPP_INFO`, `RCLCPP_WARN`, `RCLCPP_ERROR`).

### Smart Pointer Aliases

- Define standard type aliases (`using`) at the top of class definitions for cleanliness and readability.
  ```cpp
  using SharedPtr = std::shared_ptr<ClassName>;
  using ConstSharedPtr = std::shared_ptr<const ClassName>;
  ```

### Headers

- `#include` directives **must be sorted alphabetically**.
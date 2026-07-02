# Pawy — Bipedal Wheeled Walker Robot

## What is this?

Pawy is a bipedal walker robot with wheels instead of feet. The robot has 2 legs, each with 3 joints: 1 hip, 1 knee, and 1 foot-wheel. This workspace contains the ROS2 software that controls it.

## Tech Stack

- **ROS2**: Jazzy Jalisco
- **Languages**: Python (rclpy) and C++17 (rclcpp)
- **OS**: Ubuntu 24.04 (Linux)
- **Build system**: colcon / ament
- **Agents**: Codex and Pi (used interchangeably, no sub-agents)
- **Local scripts**: Shell (preferred) and Python

## Workspace Structure

```
pawy_ws/
├── src/                            # ← You are here
│   ├── AGENTS.md                   # Layer 0 — this file (identity)
│   ├── CONTEXT.md                  # Layer 1 — task routing
│   ├── stages/
│   │   ├── 01_draft/
│   │   │   └── CONTEXT.md          # Layer 2 — Stage 1 contract
│   │   └── 02_production/
│   │       └── CONTEXT.md          # Layer 2 — Stage 2 contract
│   ├── references/
│   │   └── conventions.md          # Layer 3 — naming & style conventions
│   ├── drafts/                     # Layer 4 — Stage 1 output (pseudocode .md files)
│   ├── pawy_description/           # Robot URDF/Xacro description package
│   │   └── CONTEXT.md              # Package-level context (robot glossary, sensors)
│   ├── pawy_bringup/               # Launch files and configuration package
│   └── (future packages)           # Layer 4 — Stage 2 output (production code)
├── build/
├── install/
└── log/
```

## Pipeline (MWP)

This workspace follows the Model Workspace Protocol. Work happens in two stages:

1. **Draft** (`stages/01_draft/`): The agent receives a natural language task and writes pseudocode/planning docs as `.md` files to `drafts/<draft-topic>/`.
2. **Human Review**: The human reviews the draft, edits it, and approves or rejects.
3. **Production** (`stages/02_production/`): The agent refines the approved draft into production ROS2 code under `src/`.

**Read `CONTEXT.md` for task routing. Read each stage's `CONTEXT.md` before executing that stage.**

## Existing Packages

| Package | Type | Contents |
|---------|------|----------|
| `pawy_description` | ament-cmake | URDF/Xacro files describing the robot's physical structure (2 legs × 3 joints: hip, knee, foot-wheel) |
| `pawy_bringup` | ament-cmake | Launch files (`.launch.xml` / `.launch.py`) and configuration (`.yaml`) |

## Creating New Packages

New packages go directly under `src/`. To create a package:

```bash
cd ~/pawy_ws/src
ros2 pkg create <package_name> --build-type <build-type>
```

Build type can be `ament-cmake` (for C++ packages) or `ament-python` (for Python packages).

Planned packages (TBD):
- `pawy_hardware` — hardware interface
- `lqr_controller` — LQR stabilization controller

## Building

```bash
cd ~/pawy_ws
colcon build
```

## Conventions

All code in this workspace follows the conventions defined in `references/conventions.md`. **Read that file before writing any code.**

## Agent Rules

- **No sub-agents.** The orchestrating agent does all work directly.
- **Drafts are `.md` files** containing pseudocode and planning — never executable code.
- **Production code is written only after** the human has reviewed and approved the draft.
- **Use shell scripts** for workspace building and package creation.
- **No external services**, MCP servers, or API calls.
- **Follow conventions strictly.** Violations are not acceptable in production code.
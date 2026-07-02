# Stage 1 — Draft

## Inputs

- Natural language task description (from user)
- Layer 3 (reference): `../../references/conventions.md`
- Layer 3 (reference): `../../pawy_description/CONTEXT.md` (robot glossary & sensors — load if task relates to robot hardware or description)
- Layer 4 (working): `../../pawy_description/` (if task modifies or extends the robot description)
- Layer 4 (working): `../../pawy_bringup/` (if task relates to launch files or configuration)

## Process

1. Read the task description carefully.
2. Read `references/conventions.md` to understand coding standards.
3. Read `pawy_description/CONTEXT.md` to understand robot terminology.
4. Read relevant existing code if the task modifies or extends it.
5. Write a pseudocode / planning document as a `.md` file.

### Draft must include

- **What the code will do** — clear description of the feature or change.
- **Which package it belongs in** — existing package name, or new package name with justification.
- **If new package**: name, build type (`ament-cmake` or `ament-python`), and brief rationale.
- **Key classes and function signatures** — names, parameters, return types. Follow naming conventions.
- **ROS2 interface**: topics (with message types), services, actions involved.
- **Dependencies**: other ROS2 packages, system dependencies.
- **Configuration parameters**: any `.yaml` config values needed.
- **Open questions**: anything you're unsure about, flagged for the human to resolve during review.

## Outputs

- `<task_name>.md` → `../../drafts/<draft-topic>/`

## Rules

- Output is **`.md` files only**. No executable code.
- One draft file per task unless the task naturally splits into clearly separable subtasks.
- Be **specific enough** that Stage 2 can implement directly from the draft without guessing.
- **Flag decisions** you're unsure about — do not silently pick one option.
- Follow naming conventions even in pseudocode (class names, function names, topic names).
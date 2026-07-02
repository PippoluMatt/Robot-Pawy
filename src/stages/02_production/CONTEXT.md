# Stage 2 — Production

## Inputs

- Layer 4 (working): `../../drafts/<draft-topic>/` — the approved draft from Stage 1
- Layer 3 (reference): `../../references/conventions.md`
- Layer 3 (reference): `../../pawy_description/CONTEXT.md` (robot glossary & sensors)
- Layer 4 (working): existing packages under `../../` as relevant to the task

## Process

1. Read the **approved** draft from `drafts/<draft-topic>/`.
2. Read `references/conventions.md` — follow all conventions strictly.
3. If the draft specifies a new package, create it:
   ```bash
   cd ~/pawy_ws/src
   ros2 pkg create <package_name> --build-type <ament-cmake|ament-python>
   ```
4. Implement the code following the draft and all conventions.
5. Create any necessary:
   - Source files (nodes, publishers, subscribers, services, actions)
   - Launch files (`.launch.xml` or `.launch.py`)
   - Configuration files (`.yaml`)
   - `package.xml` dependencies (add `depend`, `exec_depend`, `build_depend` as needed)
   - `CMakeLists.txt` entries (for ament-cmake) or `setup.py` entries (for ament-python)
6. Build the workspace:
   ```bash
   cd ~/pawy_ws
   colcon build
   ```

## Outputs

- Production code → `../../<package_name>/`

## Rules

- **Only proceed after** the human has reviewed and approved the Stage 1 draft.
- **Follow all conventions** in `references/conventions.md` — no exceptions in production code.
- If the draft is **ambiguous or incomplete**, stop and ask the human rather than guessing.
- Production code goes **directly under `src/`** in the appropriate package folder.
- **Never** write production code to `drafts/*`.
- **Never** write draft pseudocode to production package folders.
- After writing code, **build the workspace** to verify it compiles.
- If the build fails, fix the errors before reporting completion.
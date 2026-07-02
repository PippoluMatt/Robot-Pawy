# Pawy Workspace — Task Routing

## How to use this workspace

When you receive a task:

1. Read the task description.
2. Start at **Stage 1 (Draft)** — read `stages/01_draft/CONTEXT.md`.
3. Write your draft output to `drafts/<draft-topic>/`.
4. **Stop.** Wait for human review.
5. Once the human approves the draft, proceed to **Stage 2 (Production)** — read `stages/02_production/CONTEXT.md`.
6. Write production code to the appropriate location under `src/`.

## Shared Resources

| Resource | Path | Layer | Description |
|----------|------|-------|-------------|
| Conventions | `references/conventions.md` | 3 | Naming, style, and C++ conventions — load for both stages |
| Robot description | `pawy_description/` | 4 | URDF/Xacro files describing the physical robot |
| Robot context | `pawy_description/CONTEXT.md` | 3 | Glossary of Pawy-specific terms and sensor definitions |
| Bringup | `pawy_bringup/` | 4 | Launch files and configuration |

## Agent Info

- **Agents**: Codex and Pi (used interchangeably on the same workspace)
- **No sub-agents**: the orchestrating agent handles everything directly
- **Scripts**: Shell preferred, Python when needed
- **No external services**: no MCP, no APIs, no databases
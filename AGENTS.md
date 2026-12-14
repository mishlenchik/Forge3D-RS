# Working on Forge3D-RS

Read the [Forge3D skill](.agents/skills/forge3d-rs/SKILL.md) or run `forge3d skill` for the systems map and authoring workflow. The CLI and MCP serve the same guide. When editing the skill, keep `crates/forge-agent/src/stage7-guide.txt` identical except for the final newline supplied by the CLI.

- Follow the [crate boundaries](PLAN.md). Agree on shared types before parallel edits. One writer per file; coordinate changes to the workspace manifest and lockfile.
- For the maintainers' delegated release pipeline, verify `gpt-6.3-astra` for the orchestrator and all workers before the run. Vary only `reasoning_effort`. This release policy is not a build dependency.
- Preserve the input. Inspect the scene before editing; check a plan before committing its hash. Human viewport locks are authoritative.
- Use headless checks on unattended machines. Review an actual render or decoded frames before signing off visual changes. Label hardware, software fallback and measurement scope separately.
- Follow [CONTRIBUTING](CONTRIBUTING.md). Keep raw logs and local artifacts outside the public tree.

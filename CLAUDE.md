# Isaac Sim — Claude Code Guide

The agent guide lives in [`AGENTS.md`](AGENTS.md). It is the single source of
truth for every agent platform (Cursor, Codex CLI, Claude Code, ...). `skills/`
is the canonical, agent-agnostic location for SKILL.md-format workflow guides.

At session start, read [`AGENTS.md`](AGENTS.md) — request loop, skill layout,
library pointers.

Read [`skills/SKILLS.md`](skills/SKILLS.md) when the task spans several skills or you need their
composition order. Route to skills **on demand only** — read a skill's file when the user's request
matches its domain (e.g., `skills/profile-isaac-sim/SKILL.md` for performance work). Do not bulk-load
all skills upfront.

Follow the coding standards that `AGENTS.md` lists for the language you edit. Load
the other `.cursor/rules/*.mdc` policy files on demand when a task falls under their
domain (docs style, module structure, build and test instructions, changelogs, ...).

Skills are authored once under `skills/`. Claude Code discovers them through `.claude/skills/`.
The public export contains copies of the shipped skills. `.cursor/skills/` is retired.

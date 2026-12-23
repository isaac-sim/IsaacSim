# Isaac Sim — Agent Guide

`skills/` is the canonical, agent-agnostic location for SKILL.md-format workflow guides.

Route to skills by the `description` field in each `SKILL.md` frontmatter, which states when that skill applies. Load only the skills the task needs; do not bulk-load the library.

Read [`skills/SKILLS.md`](skills/SKILLS.md) when the task spans several skills, or when you need the composition order between them. It is a routing map, not a prerequisite for every conversation.

Cursor and Claude Code load the same skills via their respective pointer mechanisms (`.cursor/rules/agent_skills.mdc`, `CLAUDE.md`). For Codex (this file), the skills are background context — refer to them when the user's task overlaps a skill's subject.

### Repo-wide rules

The [coding standards](docs/isaacsim_libraries/development/coding-standards/index.rst) hold the C++, C, Python, and CMake code style and API documentation rules; read the pages for the language you edit. [`.cursor/rules/`](.cursor/rules/) holds the other `*.mdc` policy rules (docs style, module structure, build and test instructions, ...). Load them on demand when a task falls under their domain.

Before every commit, run `./tools/pixi.sh run --locked -e ci -- python tools/checks/pre_merge_validate.py --modified`, fix what it reports, and stage the resulting edits. See [Run formatting and lint checks](docs/isaacsim_libraries/development/policy.rst#run-formatting-and-lint-checks) for options and the compilation database that clang-tidy needs.

This checkout owns the standalone 7.x codebase:

- Reusable APIs and implementations live in `source/libraries`.
- Public consumer examples live in `source/examples`; applications live in `source/applications`.
- Use [build-docs](skills/build-docs/SKILL.md) to write, revise, or review documentation, including READMEs and
  diagrams. Apply the [documentation language policy](.cursor/rules/documentation_policy.mdc#write-for-the-reader).
  Review changed passages for readability and verify technical claims against the implementation and tests.
  When simplifying prose, keep the conditions, exceptions, and timing that determine what the reader observes.
- Start with [README.md](README.md) for build and example commands, [TESTING.md](TESTING.md) for validation,
  and [CONTRIBUTING.md](CONTRIBUTING.md) for contribution scope and requirements.
- Keep library and application READMEs short, with documentation links and any essential runtime setup or recovery
  steps. Put other guidance in the owning `docs/` directory and follow the [documentation rules](.cursor/rules/modules_docs.mdc).
- Kit applications, extensions, and adapters belong on the selected 6.x release branch.

Skills are authored once under `skills/`. Claude Code discovers them through `.claude/skills/`.
The public export contains copies of the shipped skills. `.cursor/skills/` is retired.

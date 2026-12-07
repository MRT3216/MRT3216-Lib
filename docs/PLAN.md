# MRT3216-Lib: plan

The work queue for agents in this repo. `/dispatch` picks up work from two places:

- **Phases** listed below. Each one is a phase-list line with a tier, for example:
  `1. [ ] **Phase N.** Short title. What to do, and the files it touches. **Agent:** Codex / Claude. **Tier:** standard.`
  Put the phase's steps in a `## Phase N` section under the list. Tick the box when the phase is done.
- **GitHub issues** labelled `ready` that have a `Tier:` line. Use these for single fixes and small changes. Use a phase here for multi-step work.

Tiers: **light** (docs, small mechanical edits), **standard** (normal code), **high-risk** (drive control, motor output and current limits, the odometry thread, and vision pose fusion). High-risk work runs interactively with Dan and is never dispatched. A phase is done when `npm test` passes, per the test command in `AGENTS.md`.

## Phases

None yet.


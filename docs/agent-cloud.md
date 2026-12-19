# Agent cloud, review and autos rules (MRT3216-Lib)

Moved here from `AGENTS.md` so the file agents load every session stays short. The text is unchanged. `AGENTS.md` points here, and the shared workflow rules are in its shared block (full text: `node_modules/agent-workflow/rules/shared-rules-detail.md`).

- Reviews: docs-only PRs get none. Other PRs follow the shared block: the dispatch PC posts the
  `agent-workflow/review` check and a cloud thread waits for it instead of reviewing its own work
  (`npm run review` is for a local session before pushing). Label a PR `high-risk` (or put
  `Tier: high-risk` in its body) for drive control, motor output and
  current limits, the odometry thread, and vision pose fusion (`VisionProcessor`).
- **In the cloud**, don't run `./gradlew build` (the WPILib and Maven hosts are blocked): write "Build: not run in cloud; GitHub Actions CI is the check" in the PR body. No submodule here.
- **Autos changes** (PathPlanner paths, auto commands) get a `Tier: high-risk` line in the PR body; the merge gate has no autos paths, so nothing else stops them.
- **Reviews:** a new Instinct Verdict naming the head SHA is needed after any re-push.

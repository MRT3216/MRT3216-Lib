# AGENTS.md -- MRT3216-Lib

Shared robot code for FRC 3216 (2027 control system: WPILib 2027 alpha, Java 25, AdvantageKit,
Phoenix 6, PhotonVision and Limelight, PathPlanner, YAMS), used by MRT3216-2027-Testy and the 2027
competition robot as a git submodule at their `lib/`. Maintained by Dan. Read `README.md` at the
section you need.

## Project workflow

The shared rules are in the block at the end of this file. The tools come from the
`agent-workflow` package pinned in the dev-only `package.json` (the lib is built by Gradle); this
repo's settings are in `agent-workflow.json`. Project specifics:

- In a new worktree, `npm ci`. `npm test` is the one test command: `./gradlew build` (compile and
  unit tests, the same as CI), then the shared rules drift check. It needs JDK 25.
- Nothing robot-specific here: CAN IDs, gear ratios, camera mounts, bindings and autos live in each
  robot repo. Code moves here only when more than one robot would copy it.
- Every subsystem keeps the AdvantageKit IO pattern: hardware is read into an `@AutoLog` inputs
  object and every decision is made from logged inputs, so a log replays exactly.
- Vendor library bumps start here; each robot then copies the same JSON into its `vendordeps/`.
  All vendor libraries move to a newer WPILib alpha together.
- A change here reaches a robot only when that robot moves its `lib` pointer, in its own PR.
- Reviews: docs-only PRs get none. Other PRs follow the shared block: the dispatch PC posts the
  `agent-workflow/review` check and a cloud thread waits for it instead of reviewing its own work
  (`npm run review` is for a local session before pushing). Label a PR `high-risk` (or put
  `Tier: high-risk` in its body) for drive control, motor output and
  current limits, the odometry thread, and vision pose fusion (`VisionProcessor`).
- **In the cloud**, don't run `./gradlew build` (the WPILib and Maven hosts are blocked): write "Build: not run in cloud; GitHub Actions CI is the check" in the PR body. No submodule here.
- **Autos changes** (PathPlanner paths, auto commands) get a `Tier: high-risk` line in the PR body; the merge gate has no autos paths, so nothing else stops them.
- **Reviews:** a new Instinct Verdict naming the head SHA is needed after any re-push.

<!-- agent-workflow:begin -->
## Multi-agent workflow (shared; do not edit here)

This block is synced from the agent-workflow repo (`npx --no-install agent-workflow rules sync`); a project edit is overwritten and `npm test` fails until the block matches again. Project-specific rules go outside the markers. Full text of the rules marked (detail): `node_modules/agent-workflow/rules/shared-rules-detail.md`.

- **Own worktree, own branch.** Each agent works in its own worktree on `<agent>/<topic>` (prefixes `claude/`, `codex/`, `antigravity/`, and `instinct/` for Instinct AI's pull requests); changes reach the main branch only through a pull request. Never write to another agent's worktree. Check `git worktree list` and `git status --short --branch` before editing.
- **The main checkout is for releases only:** on the main branch, clean, no edits.
- **Claim work that outlasts one session with a draft PR.** Run `npx --no-install agent-workflow status` first: work with an open PR or worktree belongs to that agent unless the owner says otherwise. Keep at most three code-writing tasks in flight.
- **Dispatch (detail).** `/dispatch` hands a ready phase to a dispatched Claude run; development goes to Claude cloud threads (Sonnet; Opus only for high-risk work and hard bugs), Claude Duet (`docs/DUET-QUEUE.md`) and, for light and standard mechanical and UI work only, Codex on the personal Plus account. Antigravity never develops. The dispatched agent follows `.dispatch/brief.md`, never pushes, and stops with `.dispatch/BLOCKED.md` when it needs the owner. `npx --no-install agent-workflow pools` shows pool choice.
- **Phase owner.** Each phase in the plan names a primary agent and a fallback; the fallback takes it only when the primary is out of quota or the owner says so. Until a plan says otherwise, the primary is Claude.
- **Review across vendors (detail).** A Claude PR gets a non-Claude review, never a Claude subagent of the same thread: Gemini (Flash; Pro when high-risk), Instinct as a free second review, Codex as the fallback for high-risk work. A fallback never uses the author's own vendor; when none is left the PR waits for the owner. A review is for one head commit: after any re-push the PR needs a new Verdict naming the new head SHA. High-risk code adds `--high-risk`. The PR body names the reviewer, model and quota pool that ran.
- **Handoff lives in the PR body:** Goal, Done (commit SHA), User-facing change (one plain sentence or `none`), Verification (results and evidence), Next step (exact task and files), Open questions.
- **Approvals.** Push your own agent branch and open or update its PR without asking; never push to the main branch. Tag, release and deploy only after the owner's yes in chat. Ask one question at a time, as selectable choices, your recommendation first.
- **Merging (detail).** When CI is green and the `agent-workflow/review` check (posted by the dispatch PC; a cloud thread waits for it, never reviews its own work, and pushes a fix when it blocks) is clear, run `npx --no-install agent-workflow gate --merge` and report it in one line. The gate stops for the owner on high-risk work, CI, deploys, releases, secrets, permission and settings files (built-in list plus `ownerReviewPaths`), or this shared block: then ask and merge only after their yes. Docs-only PRs and automatic agent-workflow bump PRs need no review. When unsure which bucket, ask.
- **Close finished threads.** When a thread's goal is done and its PR is merged or handed off, save state (memory, PR body, docs) and resolve the thread; an open idle thread keeps costing context.
- **Secrets.** The Anthropic API key is `MRT_ANTHROPIC_KEY`, never `ANTHROPIC_API_KEY` (Claude Code would bill the API, not the plan). Never copy secrets into a worktree.
- **Tests.** Run the project's tests before every push; a failing test is never skipped or weakened to get green.
- **Talking to the owner (detail).** Plain and clear, with real technical depth and no tooling jargon. Run the tools yourself; never ask the owner to type a command or look something up. One question at a time, as selectable choices, recommended first, each saying what happens if picked; one question covers every approval a batch needs.
<!-- agent-workflow:end -->

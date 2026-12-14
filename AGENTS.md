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

This block is synced from the agent-workflow repo (`npx --no-install agent-workflow rules sync`); a project edit is overwritten and `npm test` fails until the block matches again. Project-specific rules go outside the markers.

- **Own worktree, own branch.** Each agent works in its own worktree on `<agent>/<topic>` (prefixes `claude/`, `codex/`, `antigravity/`, and `instinct/` for Instinct AI's pull requests); changes reach the main branch only through a pull request. Never write to another agent's worktree. Check `git worktree list` and `git status --short --branch` before editing.
- **The main checkout is for releases only:** on the main branch, clean, no edits.
- **Claim work that outlasts one session with a draft PR.** Run `npx --no-install agent-workflow status` first: work with an open PR or worktree belongs to that agent unless the owner says otherwise. Keep at most three code-writing tasks in flight.
- **Dispatch.** Claude Code hands a ready phase to a dispatched Claude run with `/dispatch` (Codex and Antigravity only review, never develop: routing never picks either as a developer). Development goes to Claude cloud threads (Sonnet; Opus only for high-risk work and hard bugs) and to Claude Duet through the agent-workflow Duet queue (`docs/DUET-QUEUE.md`); the dispatched agent follows `.dispatch/brief.md`, never pushes, and stops with `.dispatch/BLOCKED.md` when it needs the owner. Check the backup pool has quota before a backup run. `dispatch` already starts with the backup when its pool has fewer limit hits in the last 24 hours (`npx --no-install agent-workflow pools` shows the choice; `--no-route` turns it off).
- **Phase owner.** Each phase in the plan names a primary agent and a fallback; the fallback takes it only when the primary is out of quota or the owner says so. Until a plan says otherwise, the primary is Claude.
- **Review across vendors.** A Claude PR gets a non-Claude review, never a Claude subagent of the same thread. A review is for one head commit: after any re-push the PR needs a new Verdict that names the new head SHA. Claude's code is reviewed by Gemini (Flash; Pro when high-risk), with Instinct as a free second review and Codex (3 reviews a day) as the fallback for high-risk work only. Codex's, Instinct's and Antigravity's go first to Claude on the Anthropic API credit (Sonnet, the `claude-api` reviewer, on the machine where `MRT_ANTHROPIC_KEY` is set), then Antigravity's Claude pool (Sonnet; not for Antigravity's own code), then Claude Code (Sonnet, spend-capped). A fallback never uses the author's own vendor, in the order the README gives (Gemini Flash among them); when none is left the PR waits for the owner, and a same-vendor review never counts. Routine reviews pick the reviewer whose quota pool has the fewest limit hits in the last 24 hours, the order above breaking ties; `--with`, `--model` and any high-risk review are never rerouted. High-risk code adds `--high-risk`: Gemini Pro first on Claude's branches (Codex, short on quota, is its fallback and breaks ties); Codex (Astra) first on other agents' branches but Codex's own, which goes to Claude Code on Opus ($5 cap); a fallback keeps the high-risk tier (Antigravity's Gemini orchestrator (Neon), then Claude on the API credit, Claude Code and Antigravity's Claude, all on Opus) or is labelled NOT high-risk. A reviewer whose sign-in expired is skipped and named in the status, with its fix. A review by Instinct that ran out of quota is recorded with `usage limit --tool instinct`. The PR body names the reviewer, model and quota pool that ran.
- **Handoff lives in the PR body:** Goal, Done (commit SHA), User-facing change (one plain sentence or `none`), Verification (results and evidence), Next step (exact task and files), Open questions.
- **Approvals.** Push your own agent branch and open or update its PR without asking; never push to the main branch. Tag, release and deploy only after the owner's yes in chat. Ask one question at a time, as selectable choices, your recommendation first.
- **Merging.** Work moves on without the owner wherever the gate allows. When CI is green and the cross-vendor review is clear (the owner's dispatch PC reviews every open agent PR and posts the `agent-workflow/review` check, findings in a PR comment; a cloud thread waits for that check instead of reviewing its own work, and pushes a fix when it is blocking), run `npx --no-install agent-workflow gate --merge`: for light and standard work it marks the PR ready and merges it; report that in one line. The gate stops for the owner on high-risk work, a change to CI, deploys, releases, secrets or permission and settings files (its built-in list plus the project's `ownerReviewPaths`), or to this shared rules block: then ask for their review and merge only after their yes. Docs-only PRs and automatic agent-workflow bump PRs need no review. When unsure which bucket, ask.
- **Secrets.** The Anthropic API key is `MRT_ANTHROPIC_KEY`, never `ANTHROPIC_API_KEY` (Claude Code would bill the API, not the plan). Never copy secrets into a worktree.
- **Tests.** Run the project's tests before every push; a failing test is never skipped or weakened to get green.
- **Talking to the owner.** Plain means clear, not simplified: give real technical depth, but never make the owner decode tooling jargon, flags or file names. Run the tools yourself (`npx --no-install agent-workflow status`, `/dispatch`, reviews); never ask the owner to type a command you can run or find something you can look up. Ask one question at a time, as selectable choices, recommended option first, each saying what happens if picked. Put every approval a batch needs (each owner-reviewed merge, tag, deploy) into that one question; the yes covers exactly that list.
<!-- agent-workflow:end -->

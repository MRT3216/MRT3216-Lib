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
- **Cloud runs, reviews, high-risk tiers and autos changes:** `docs/agent-cloud.md` (read it before a cloud thread builds, reviews or merges).

<!-- agent-workflow:begin -->
## Multi-agent workflow (shared; do not edit here)

Synced from the agent-workflow repo (`npx --no-install agent-workflow rules sync`); a project edit is overwritten and `npm test` fails until it matches. Project rules go outside the markers. **These lines are the rules in short; the full text of every rule is in `node_modules/agent-workflow/rules/shared-rules-detail.md`, and it binds you too: always before dispatch, review or merge work, and whenever your task touches a rule, read that rule's section (its rule map names it; a mixed task may need several); you need not read the sections your task does not touch.**

- **Worktree and branch:** own worktree, branch `<agent>/<topic>`; never write to another agent's worktree; changes reach main only by PR; the main checkout is for releases only (on main, clean, no edits). Run `git worktree list` and `git status --short --branch` before editing.
- **Tools missing in a cloud session** (the install cannot fetch the private `agent-workflow` package): attach `CSGuy57/agent-workflow` read-only with the `add_repo` tool, then install again; if git still tries SSH, first run `git config --global --add url.https://github.com/.insteadOf X` twice, with X as `ssh://git@github.com/` and as `git@github.com:`. If it cannot be attached, say so in the PR body, check the open PRs, pushed branches and issue comments on GitHub before you start, and leave the merge to a session that has the tools.
- **Claim:** work beyond one session gets a draft PR; run `npx --no-install agent-workflow status` first (work with an open PR, a pushed branch or a worktree belongs to that agent unless the owner says otherwise); at most three code-writing tasks in flight.
- **Dispatch and phases:** `/dispatch`; Claude cloud threads and Duet develop, Antigravity never; the plan names a primary and fallback agent.
- **Review:** a Claude PR needs a non-Claude review of its head SHA (new Verdict after any re-push); high-risk adds `--high-risk`; the PR body names the reviewer.
- **Handoff in the PR body:** Goal, Done (SHA), User-facing change, Verification, Next step, Open questions.
- **Approvals:** push your own agent branch and open or update its PR freely, never push main; tag, release, deploy and any change to permission or settings files only after the owner's yes in chat.
- **Merging:** CI green and `agent-workflow/review` clear, then `npx --no-install agent-workflow gate --merge`; the gate stops for the owner on high-risk work, CI, deploys, releases, secrets, settings files or this block.
- **Close finished threads** once the PR is merged or handed off.
- **Secrets:** the key is `MRT_ANTHROPIC_KEY`, never `ANTHROPIC_API_KEY`; never copy secrets into a worktree.
- **Tests:** run the project's tests before every push; never skip or weaken one.
- **Owner:** plain, one question at a time as choices, recommended first, run tools yourself.
<!-- agent-workflow:end -->

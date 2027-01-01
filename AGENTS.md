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

Synced by `npx --no-install agent-workflow rules sync`; `npm test` fails on edits; project rules go outside the markers. **These are short forms. The full rules in `node_modules/agent-workflow/rules/shared-rules-detail.md` bind you too: read the section for any rule your task touches (its rule map names it), always before dispatch, review or merge work.**

- **Worktree:** own worktree and `<agent>/<topic>` branch, never another agent's; main changes only by PR; the main checkout is for releases only (on main, clean, no edits). Before editing: `git worktree list`, `git status --short --branch`.
- **Cloud session without the tools** (private package won't install): attach `CSGuy57/agent-workflow` read-only with `add_repo`, reinstall; if git still tries SSH, first run `git config --global --add url.https://github.com/.insteadOf X` for X = `ssh://git@github.com/` and `git@github.com:`. If it can't be attached: say so in the PR body, check open PRs, pushed branches and issue comments before starting, and don't merge.
- **Claim:** run `npx --no-install agent-workflow status` first; an open PR, pushed branch or worktree means the work is that agent's unless the owner says otherwise. Work beyond one session gets a draft PR. At most three code-writing tasks in flight.
- **Review:** a Claude PR needs a non-Claude review of its head SHA (again after any push); high-risk adds `--high-risk`; the PR body names the reviewer.
- **PR body:** Goal, Done (SHA), User-facing change, Verification, Next step, Open questions.
- **Approvals:** push your own branch and open or update its PR freely, never push main; tag, release, deploy or change permission or settings files only after the owner's yes in chat.
- **Merge:** when CI is green and `agent-workflow/review` clear, `npx --no-install agent-workflow gate --merge`, which stops where the owner must decide.
- **Secrets and tests:** the key is `MRT_ANTHROPIC_KEY`, never `ANTHROPIC_API_KEY`; never copy secrets into a worktree; run tests before every push, never skip or weaken one.
- **Owner:** plain words, one question at a time as choices, recommended first; run tools yourself.
- **Close finished threads** once the PR is merged or handed off.
<!-- agent-workflow:end -->

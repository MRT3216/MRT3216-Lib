# Agent cloud, review and autos rules (MRT3216-Lib)

Moved here from `AGENTS.md` so the file agents load every session stays short. `AGENTS.md` points here, and the shared workflow rules are in its shared block (full text: `node_modules/agent-workflow/rules/shared-rules-detail.md`).

- Reviews: docs-only PRs get none. Other PRs follow the shared block: the dispatch PC posts the
  `agent-workflow/review` check and a cloud thread waits for it instead of reviewing its own work
  (`npm run review` is for a local session before pushing). Label a PR `high-risk` (or put
  `Tier: high-risk` in its body) for drive control, motor output and
  current limits, the odometry thread, and vision pose fusion (`VisionProcessor`).
- **In the cloud**, run `./gradlew build` before pushing when the environment can reach the vendor hosts
  (`frcmaven.wpi.edu`, `maven.ctr-electronics.com`, `3015rangerrobotics.github.io`, `maven.photonvision.org`,
  `cdn.yassrobotics.com`); Dan's `MRT3216-Lib` cloud environment allows all five. It needs JDK 25:
  `apt-get install -y openjdk-25-jdk-headless`, then
  `JAVA_HOME=/usr/lib/jvm/java-25-openjdk-amd64 ./gradlew build` (about a minute). Put the result in the PR body.
  - Where a vendor host is blocked, write "Build: not run in cloud; GitHub Actions CI is the check" instead.
  - `npm ci` fails in the cloud without access to the private `agent-workflow` repo, so `npm test` can't run
    there; CI's "Shared rules check" covers that part.
  - No submodule here.
- **Autos changes** (PathPlanner paths, auto commands) get a `Tier: high-risk` line in the PR body; the merge gate has no autos paths, so nothing else stops them.
- **Reviews:** a new Instinct Verdict naming the head SHA is needed after any re-push.

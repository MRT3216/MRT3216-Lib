# MRT3216-Lib: plan

The work queue for agents in this repo. `/dispatch` picks up work from two places:

- **Phases** listed below. Each one is a phase-list line with a tier, for example:
  `1. [ ] **Phase N.** Short title. What to do, and the files it touches. **Agent:** Codex / Claude. **Tier:** standard.`
  Put the phase's steps in a `## Phase N` section under the list. Tick the box when the phase is done.
- **GitHub issues** labelled `ready` that have a `Tier:` line. Use these for single fixes and small changes. Use a phase here for multi-step work.

Tiers: **light** (docs, small mechanical edits), **standard** (normal code), **high-risk** (drive control, motor output and current limits, the odometry thread, and vision pose fusion). High-risk work runs interactively with Dan and is never dispatched. A phase is done when `npm test` passes, per the test command in `AGENTS.md`.

## Phases

From `docs/elite-practices.md` (Dec 7, 2026). Phases 1 to 4 can be dispatched; the high-risk work
below runs interactively with Dan. Status checked against `main` on Dec 9, 2026.

1. [x] **Phase 1.** DriveToPose tests. Unit tests that pin today's `DriveToPose` behaviour before any control change: tolerance, angle wrap, `end()` stopping the drive, `isFinished` with and without `finishAtGoal`. Files: `src/test/java/org/mrt3216/lib/auto/DriveToPoseTest.java` (new); no change to `auto/DriveToPose.java`. **Agent:** Codex / Claude. **Tier:** standard. Done in PR #17; PR #18 extended the tests.
2. [x] **Phase 2.** Loop-stage timing. Add `util/LoggedTracer` (reset at loop start, `record(name)` logs milliseconds since the last record, as 6328 does) and call it at the end of `SwerveDrive.periodic` and `Vision.periodic`, with a unit test. Files: `util/LoggedTracer.java` (new), `drive/SwerveDrive.java`, `vision/Vision.java`, a test. **Agent:** Codex / Claude. **Tier:** standard.
3. [x] **Phase 3.** Shot solver. A pure `ShotSolver` (6328-style: phase-delay step, setpoint velocity at the launcher, iterated time-of-flight lookahead with a simple drag term, launcher-offset aim, aim-rate output, validity range) returning a record, with unit tests for a still robot, a robot driving straight at the target and one driving sideways. No robot wiring. Files: new package `shooting/`, tests. **Agent:** Claude / Codex. **Tier:** standard.
4. [x] **Phase 4.** Sim camera ground truth. Add a simulation-only true pose for the drive (integrated from the simulated modules, with optional injected wheel slip) that robots can pass to `VisionIOPhotonVisionSim`'s pose supplier instead of the estimated pose, so sim shows vision correcting drift. Testy's wiring change follows in its own repo. Files: `drive/ModuleIOSim.java` or a new sim-pose class, `drive/SwerveDrive.java`, a test. **Agent:** Codex / Claude. **Tier:** standard.

### High-risk (interactive with Dan, never dispatched)

- DriveToPose: heading override. **Open, not in code.** PR #18 did other DriveToPose work (target read once per loop, issue #16; profile-velocity feedforward; setpoint/goal logging; `atGoal` tolerance check).
- [x] VisionProcessor: windowed yaw-rate check (0.3 s) for single-tag frames only; per-camera frame-timeout `Alert` and frame-age log. Done in PR #19 (merged Dec 7).
- SwerveDrive: tilt-scaled wheel odometry behind a flag, off by default. **Open, not in code.** PR #24 did other SwerveDrive work (commanded field velocity and pose at a past time).
- Vision: log-only trial of PhotonVision's constrained SolvePnP on one camera.


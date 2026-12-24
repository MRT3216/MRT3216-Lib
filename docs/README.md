# Docs: start here

One line per page, most used first. The repo's own `README.md` covers what is in the Lib and how
robots use it; `AGENTS.md` has the rules for agents.

- [how-to-add-a-mechanism.md](how-to-add-a-mechanism.md): copy `BenchMechanism`'s shape for an arm, elevator, roller or flywheel, and what to log and test.
- [systemcore-notes.md](systemcore-notes.md): SystemCore hardware and software facts for Testy's first day and the 2027 robot, each with its source.
- [elite-practices.md](elite-practices.md): what 6328, 254, 1678 and 2910 do that we should adopt (research of Dec 7, 2026).
- [PLAN.md](PLAN.md): the work queue for agents: phases with their tier and status. Read only the phase you were asked to do.
- [plans/vision-recovery-test.md](plans/vision-recovery-test.md): plan for a test that the vision-to-odometry path rejects stale frames and recovers after a camera dropout.
- [design/can-health.md](design/can-health.md): approved design (not built yet) for spotting CAN bus faults, with a pit card you can use today.
- [design/pit-check.md](design/pit-check.md): approved design (not built yet) for a pit check that tests each swerve motor and mechanism and compares it with its own healthy numbers.
- [design/robot-base.md](design/robot-base.md): approved design for robot start-up and deploy checks in the Lib (issue #35).
- [LIB-RANKED-FINDINGS-2026-12-24.md](LIB-RANKED-FINDINGS-2026-12-24.md): the findings of that review ranked, which are fixed on a branch, and the steps each plan phase still has open.
- [REVIEW-2026-12-23.md](REVIEW-2026-12-23.md): full review of Dec 23, 2026, with every finding and the phase that fixes it.
- [REVIEW-2026-12-07.md](REVIEW-2026-12-07.md): code review snapshot of Dec 7, 2026.

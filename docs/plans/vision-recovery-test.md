# Vision recovery integration test

- **Implementation tier** standard, tests only
- **Proposed implementer** Claude

## Goal

Prove that the real Lib vision-to-odometry path rejects stale observations and corrects
translation drift after a camera dropout. PR #109 exercises PhotonVision's native camera and
multi-tag solver. This test exercises the rest of the path, through the real `Vision` subsystem
and the pose estimator inside `SwerveDrive`.

## Fixture

- Add `src/test/java/org/mrt3216/lib/vision/VisionRecoveryTest.java`. Use the setup pattern from
  `SwerveDrivePeriodicTest` for four scripted `ModuleIO` instances and a connected, fixed-heading
  `GyroIO`. Use the normal `SwerveDrive` and `Vision` constructors, with a two-tag synthetic field
  and a trusted camera. Keep all fixture values in the test.
- Initialize desktop HAL, pause the simulation clock, and advance it in 20 ms ticks. Give every
  module one sample per tick at the current robot timestamp. Run `drive.periodic()` before
  `vision.periodic()` so the pose estimator has the latest wheel sample. Seed the odometry history
  at the start, then track both `drive.getPose()` and `drive.getSimTruePose()`.
- A scripted `VisionIO` should emit the same multi-tag frame and tag records that
  `VisionIOPhotonVision` provides. Build the field-to-camera transform from **ground truth at
  capture time** and the known robot-to-camera mount. Use the real `VisionFaultInjector` on the raw
  inputs. Keep NetworkTables delivery and PhotonVision simulation timing in the existing smoke
  test so this regression has no sleeps or random inputs.
- Observe deliveries through a test-only forwarding `VisionConsumer` if useful. It must delegate
  heading history, yaw rate and measurement application to the real drive. Prefer existing
  `Vision/Summary/RejectCounts/TOO_OLD` output for the rejection reason if it can be read without
  starting a global logger. Otherwise verify non-delivery and unchanged pose in this test, and
  rely on `VisionFaultInjectorTest` for the exact reason.

## Scenario and pass conditions

1. **Warm up.** Start at a known field pose. At least one nominal observation must reach the drive.
   Confirm the estimated and true positions agree within 1 cm before adding faults.
2. **Dropout and slip.** Keep the camera connected. Drop all frames using the injector and set
   `drive.setSimSlipFraction(0.25)`. Script 1.2 m of encoder travel straight ahead. Assert zero
   vision deliveries during the dropout and a translation error near the analytically expected
   0.30 m (for example, 0.28–0.32 m).
3. **Stale observation.** Stop the wheels and continue to tick stationary odometry so the estimator
   still holds history for the frame under test. Allow one ground-truth observation through with
   extra latency of roughly 0.45 s. This exceeds the default 0.30 s vision age limit and fits
   inside the estimator's roughly 1.5 s history. Confirm the stale timestamp is inside populated
   odometry history, the observation does not reach the estimator, and the translation error
   stays unchanged within a small tolerance. Observe `TOO_OLD` where the fixture can read it.
4. **Fresh observations.** Clear the injector and send distinct fresh capture timestamps with
   a small, fixed age. Keep the wheels stationary and do not reset either pose. Within a fixed
   number of simulated ticks, assert that fresh observations reach the drive and cut the
   pre-recovery translation error by at least half. Check that ground truth and heading stay
   unchanged during recovery. Include pre- and post-recovery errors in assertion messages.

## Verification and handoff

- Run the focused test by itself and through the full `npm test` suite on JDK 25. Restore simulation
  timing and unregister any constructed subsystems in cleanup, following existing test patterns.
- Verify failure with two temporary local controls. Submit the estimated pose as camera truth
  and confirm the recovery assertion fails. Separately, deliver the stale frame as fresh and
  confirm the stale-phase assertion fails. Revert both controls before committing.
- Keep the implementation in test sources. If the regression exposes a production change to
  vision filtering, estimator behavior, or odometry, report it separately for owner review.
  No robot submodule bumps are needed for the Lib test.

Claude review should check the fixture against the current IO contracts, especially capture-time
ground truth, estimator history coverage, and the failure controls.

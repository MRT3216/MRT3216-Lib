# SystemCore notes

Hardware and software facts about SystemCore that matter on Testy's first day and for the 2027
robot. Most come from teams who ran SystemCore alpha units in 2025 and 2026. Each fact names its
source. **Checked Dec 23, 2026**, against WPILib 2027 alpha 7 (our pin) and beta 1 (latest, Dec 19).
Check a fact again before relying on it at an event, and update the date here when you do.

Testy's [first-day test plan](https://github.com/MRT3216/MRT3216-2027-Testy/blob/main/docs/first-day-test-plan.md)
links here.

## Electrical and I/O

- **Analog inputs read 0 to 3.3 V, not 0 to 5 V, and the analog supply is 3.3 V.** A sensor that
  needs 5 V or outputs 0 to 5 V misreads or does not work. 6328 measured 3.3 V at the input reading
  as 2.2 V on an early unit and had to rescale. The original Thrifty absolute encoder is 5 V only;
  later revisions have a solder jumper for 3.3 V. Check every analog sensor's datasheet before
  wiring it. Source: [6328 SystemCore alpha thread, post 22](https://www.chiefdelphi.com/t/frc-6328-mechanical-advantage-systemcore-alpha-build-thread/503556?page=2)
  (July 2025).
- **All four USB ports share one USB 3 bus.** Several raw camera streams, or a camera plus a USB
  drive for logs, can saturate it. Keep cameras on the Orange Pis over Ethernet. Source: same
  thread, post 34 (July 2025).
- **Mount it on metal.** On an aluminum plate it ran about 20 °C cooler than on wood, where the case
  got too hot to pick up. Source: same thread, post 22.
- 6328's unit had its screen fail after a few hours (a known alpha issue). Do not depend on the
  screen for status; use the Driver Station and logs. Source: same thread, post 22.

## Built-in IMU: do not use it for heading

- Yaw drifted up to about **1°/min** sitting still, and it was sensitive enough that a spin test
  ended 17.5° off. Source: same thread, post 35 (July 2025).
- Yaw **wraps** (no continuous value), so code that expects an accumulating angle breaks at the
  wrap. Source: same thread, post 35.
- **Use the Pigeon 2 for heading.** Testy and the 2027 robot already do (`TunerConstants`, Pigeon 2
  on the CANivore). The built-in IMU is fine to log for comparison.

## CAN and the CANivore

- **Device timestamps with under 500 µs error need a CANivore.** CTRE (quoted on Chief Delphi):
  "the CANivore allows for us to guarantee that the error in device timestamps is below 500 us"
  (typically within 300 µs), and "that level of precision is not possible with the Systemcore
  buses". Timesync relies on the CANivore. This is why our swerve stays on a CANivore (Dan, Dec 10).
  Source: [CANivore for 2027 thread](https://www.chiefdelphi.com/t/any-updates-on-whether-canivore-will-be-recommended-needed-for-2027/523201?page=2)
  (Aug 2026).
- SystemCore's own CAN buses ran at CAN 2.0 speeds on early units; 6328 saw just under 50 % bus use
  with 200 Hz odometry. If the swerve ever moves to a SystemCore port, drop odometry to 100 Hz
  (Testy's first-day plan says the same). How many of its buses are CAN FD capable is disputed in
  the CANivore thread above. Source: 6328 thread, post 22.
- **A CANivore may add a bus in 2027 but not in 2028**, according to FIRST's rule preview. Check the game
  manual. Source: [the preview, reposted](https://www.chiefdelphi.com/t/523740) (Aug 2026).
- **A CANivore-to-SystemCore link drop zeroed every device on it for up to 1.3 s** on Spectrum
  3847's robot; integrating those zeros moved their fused pose 45 m. Until Lib issue
  [#56](https://github.com/MRT3216/MRT3216-Lib/issues/56) (odometry guard) is merged, our odometry
  integrates such zeros too. On Testy, if the pose jumps, look for a `connected` input going false
  in the log at that moment. Source: [Spectrum 3847 2026-FM-SystemCore](https://github.com/Spectrum3847/2026-FM-SystemCore)
  (their `OdometryGuard`; no license, ideas only).

## Image and WPILib versions

- **WPILib 2027 alpha 7** (our pin) runs on SystemCore images 14 to 17. **Use image 17.** Earlier images
  locked up and rebooted in matches, and 17 has a matching CANivore driver. Alpha units take a different
  image file from beta and production units. Sources: the image release notes and
  [team reports](https://www.chiefdelphi.com/t/521852).
- **Beta 1** (Dec 19) needs image 2027.1.x and new builds of every vendor library, and it moves the field
  origin to the center of the field. See Phases 15 and 16 in [PLAN.md](PLAN.md). Source:
  [allwpilib releases](https://github.com/wpilibsuite/allwpilib/releases).
- **SystemCore's own battery reading is wrong** by a few tenths of a volt or more, in either direction,
  until the kickoff image. Compare it with a meter. Source:
  [SystemcoreTesting issue 306](https://github.com/wpilibsuite/SystemcoreTesting/issues/306).
- **Wait 30 s after disabling before switching off** on images before 2027.1.0. Written data could take
  that long to reach the disk.
- We tried alpha 8 on Dec 13 and went back: the pinned PhotonLib fails to load on it (`libcscore.so`
  missing; see the README versions section). The plan now skips alpha 8 and goes to beta 1.
- A SystemCore delivered with a newer image may not run alpha 7 code. On day one, write down the
  image version (Testy plan, phase 1) before reimaging.

## Vision

- **PhotonVision is discouraged on SystemCore itself**: it is built to be the only program on its
  device. Keep it on the Orange Pis. Source: 6328 thread, post 29.
- **Mount cameras so they never look at a tag straight on.** Head-on, the pose solve has two
  near-equal answers and the pose can flip. Angle the cameras, and reject single-tag poses that
  disagree with the gyro. Source: [CD: pose estimation degrades when the camera is normal to the
  tag](https://www.chiefdelphi.com/t/pose-estimation-degrades-when-the-camera-is-normal-to-the-apriltag-plane/514907)
  (Feb 2026).
- PhotonVision's automatic calibration and calibration uncertainty view are in the PhotonVision
  build we pin (dev-v2027.0.0-alpha-2-88-g14cc2298). Use them when calibrating Testy's cameras.
  Source: PhotonVision PRs #2645 and #2344, both before our pinned commit.

## Development laptops

- **Phoenix 6 and PhotonLib have no Windows ARM64 natives in our pinned versions.** Our
  `vendordeps/Phoenix6-26.70.0-alpha-2.json` lists `windowsx86-64` but no `windowsarm64`, and
  `photonlib.json` is the same. On a Windows ARM laptop (Snapdragon), install the x64 WPILib and
  run it under emulation; otherwise simulation and tests that load those libraries fail. CTRE has
  said Windows ARM64 arrives with its 2027 beta 1, and PhotonLib added it after our pin (PR #2666);
  check again when we move versions. Source: our vendordep JSONs.

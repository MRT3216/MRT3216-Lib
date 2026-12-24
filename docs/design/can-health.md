# CAN bus fault monitor

Design, Dec 23, 2026. Status: **approved by Dan on Dec 23, 2026, not built.** Do not start building until
Dan says to. The work is listed as phases
in [PLAN.md](../PLAN.md).

**Have a CAN problem today? Go to the [pit card](#pit-card-do-this-now-no-code-needed). It needs no code.**

Words used here:

- **CANH and CANL:** the two CAN wires, yellow and green. Every device on a bus shares them.
- **Daisy chain:** the wires go from one device to the next in a line.
- **Terminator:** a 120 ohm resistor. Each end of a bus needs one.
- **CANivore:** the USB box that runs the swerve's CAN bus. It has one terminator built in.
- **REC and TEC:** counts of receive and transmit errors. They go up with errors and come back down.
- **Bus-off:** so many errors that the controller stopped talking on the bus.

## Why

In 2026 a damaged CAN wire that failed now and then took a long time to find. The robot raised "disconnected" alerts, but nothing said that they were all one fault or what to check,
and nothing was left on screen after the match.

Goal: in the first match where it happens, the pit reads one sentence such as:

> The swerve motors stopped hearing "enabled" 12 times (2.4 s in all) while the Driver Station had the
> robot enabled. Battery was normal. Check the Drivetrain CAN wires. Run the wiggle test.

### What the fault looked like in a match log

We went back to a 2026 match log recorded while that wire was bad. It changed this design.

- **The motors kept sending data during the stutters.** Some dropped off the bus only after the final
  shutdown. What they lost first was the "robot is enabled" message.
  108 times, all eight swerve motors reported that the robot was disabled while the Driver Station said
  enabled. Most lasted about 0.18 s, which the drivers saw as a stutter. The last one never ended, and
  the robot sat still for the final 44 s.
- **So an alert that waits for every device to go silent would have missed nearly all of it.**
- In most cases the whole bus went quiet for about 10 ms first. The motors gave up about 0.08 s later.
- Longer data gaps (over 30 ms) hit almost only five devices: one whole module and part of the module
  next to it. The cut wire was found near that module.
- An earlier log shows the same five devices stuck at their default signal rate from startup, so the
  wire was probably already bad then. That was a warning nobody could see.
- **It did not show at rest.** There was no data loss at all in the two minutes disabled before the
  match. Shutdowns were much more likely when the drive motors pulled hard, but a few happened with almost
  no current.
- About a dozen short pit and test logs from the same weeks look clean. Most were gentle runs, so a
  clean one proves little.
- Battery voltage did not explain it, and the robot code did not change its thread priority, which CTRE
  says can also delay the enable message.

We do not know why the enable message stopped for 0.2 s at a time. A CAN controller restarting after
bus-off is the best guess. Those logs hold no error counters, so the new code must record them.

## What it can and cannot tell you

| Fault | Will the robot notice? | Can it say where? |
|---|---|---|
| Motors stop hearing "enabled" while still sending data (what we had in 2026) | Yes | Not by itself. The devices with the most data gaps point to a section |
| Short between the two CAN wires, 0.1 s or longer | Yes | **No.** A short stops the whole bus wherever it is. Use the wiggle test and a meter |
| Short of a few ms | Unknown until the bench test | No |
| One device's connector or tap | Yes | Yes, that device |
| Clean break in a daisy chain | Yes | Probably, to one cable, once the wiring order is recorded. It reads as "break **or** lost power after device 7" |
| A device losing power | Yes | Yes. It should report a reboot when it returns (confirm on the bench) |
| CANivore USB cable | Yes, the status read itself fails | Yes |
| A wire rubbed thin that has not shorted yet | **No** | Only inspection, or a meter while someone moves the wires |

This would not have prevented the first failure. It should cut the hunt to one or two pit
visits. It also cannot work around the fault: on SystemCore, robot code cannot resend the enable message.

## Facts the design rests on

- WPILib's own CAN status call only returns an error on SystemCore in alpha 7 and beta 1. Use
  Phoenix's `CANBus.getStatus()`.
- `getStatus()` can block for up to 1 ms, so it belongs on a background thread. Today it runs on the
  main loop every 25 loops, for the drive bus only, and nothing evaluates it (`CanBusIOPhoenix`).
- The error counters (`REC`, `TEC`) fall again within tens of milliseconds, so they can miss a short
  burst. Alert on counts that only go up (bus-off, restart) and on how old each device's newest frame
  is. **Not proven yet:** that these counts behave this way on a CANivore. CTRE's docs do not say.
- The module `connected` flags wait 0.5 s before they drop. That is right for control, but it hides
  short dropouts from the log.
- On the pinned Phoenix alpha, devices do not report their own CAN trouble. **Phoenix 27 beta 1 adds
  `getIsDeviceCANGood()`** on every device, made for finding short disconnects. If the device says
  good but the robot cannot see it, the controller is dropping frames. If the device says bad, suspect
  the wire. Add an optional field for it now, and use it once we are on the beta.
- **Asking for a signal rate can fail without a word.** In one of our 2026 logs, three of the
  eight swerve motors and two of the four encoders stayed at their default 100 Hz. Odometry was set for
  250 Hz and ran at about 120 Hz for the whole log. Nothing reported it. The Lib has the same gap: `ModuleIOTalonFX.applyStatusRates` and `GyroIOPigeon2` ignore
  the returned status.
- **Each TalonFX reports whether it hears "enabled"**: `getRobotEnable()`, in the pinned alpha. CANcoders
  and the Pigeon have no such signal. `ModuleIOTalonFX` calls `optimizeBusUtilization()`, which can turn
  off signals nobody asked for, so give this one a rate first.
- The pinned alpha's `getStatus()` also has a bus state, a restart count and a bus error count. The 2026
  library does not.
- Bus totals can look fine while devices drop out. Team 3061's sample match logs show the CANivore as
  "OK" for whole matches with real errors in the alerts. Per-device frame age is the main detector.

## Part 1: see it

- `CanBusIO` and the `Drive/CanBus` log keys stay. A background thread reads each bus 10 to 20 times
  a second and the main loop copies the newest result. A sample counter shows if the thread stalls.
- For each swerve device, log the age of its newest frame, before the 0.5 s wait. Use the frame
  timestamp, not `isOK()`, whose time limit is not documented. Count a dropout only when the age passes
  the larger of 2.5 update periods and 35 ms. Team 6829 uses 35 ms on its 250 Hz CANivore, because
  normal jitter goes past 2.5 periods there. A real dropout shorter than that is hidden, so check the
  number on Testy. Use 2.5 periods alone on slower buses.
- At boot, check the status of every rate request, retry it, then compare the rate asked for with the
  rate measured. Log the real odometry rate and raise an alert if it is under 90% of the request.
- Log battery voltage and the brownout flag beside every event. **A brownout also makes a robot stutter
  or die**, and from the driver station it looks the same. A brownout shows low voltage and motors that
  still answer. A CAN fault shows normal voltage and devices that go silent.
- For each swerve motor, log what `getRobotEnable()` says and compare it with the Driver Station.
- Four alerts only:
  1. **Swerve motors not hearing "enabled":** the Driver Station has been enabled for at least 0.25 s, but a
     motor whose data is fresh has said "disabled" for more than 50 ms. Count the events and the seconds
     lost. If battery voltage was normal, say so and point to the CAN wires. Ignore the first 0.25 s after
     any enable or disable. We ran this rule over our 2026 logs as if on a 50 Hz robot loop. It raised
     107 events in the bad match and none in eight clean runs (168 s enabled). Still to be checked on Testy.
  2. **Whole bus stopped:** every device that was answering went silent together for 100 ms. Skip
     loops that were themselves slow. This one alert replaces the 13 single ones.
  3. **CANivore link lost:** the status read fails.
  4. **CAN bus errors:** the bus-off or restart count went up since boot.
- **An alert stays on screen after the match, even if the bus looks fine again.** This fault comes and
  goes.
- Not-enabled count and seconds, bus drops, seconds down, bus-off count and data gaps for each device go
  into the match summary. List the gaps by device, so a group of neighbours stands out. If the same
  devices also failed to get their signal rate at boot, say so.
- All decisions come from logged inputs and logged time, so a replay gives the same answer.

## Part 2: prove it on the bench

One session on Testy, robot disabled and on blocks, with a mentor present.

- One person holds the Driver Station and nobody enables.
- Short only CANH to CANL. Never let a CAN wire touch 12 V or the frame.
- Main breaker off before joining or cutting any wire.
- Undo each fault before the next one. At the end, remove the switch, tug every connector you touched,
  and watch all 13 devices for 5 minutes before anyone enables.

Make six faults on purpose:

1. Short the CAN pair with a momentary switch.
2. Unplug one device's CAN connector only.
3. Pull one breaker (do not unplug live power leads).
4. Unplug the far half of the chain.
5. Unplug the CANivore's USB cable.
6. Open **one** of the two CAN wires, not both, partway along the chain. This is the closest to a cut wire.
   Do it with a small switch, as in fault 1.

Nobody enables here, so this session cannot prove alert 1. Test that one with unit tests that copy
the 2026 pattern: 0.18 s of "disabled" with fresh data.

Write down: which counts move, what the status code says, whether a CAN-only unplug sets the reboot
flag, how long the bus takes to recover, and when `isOK()` goes false. Set the limits from this log
and delete any alert the hardware cannot support.

## Part 3: find it

**Wiggle test** (robot disabled)
- 30 s with nobody touching the robot. Any event here means the bus is bad at rest.
- Then a large green or red block and a live event count while someone moves one cable at a time.
- While the test is open, all outputs are held at neutral **even if someone enables the robot**, until
  the test is closed and the robot is disabled again. The Lib can do this for the drive. Each robot repo
  must connect its mechanisms too, with a test. This is only a backup. **The real rule is that the robot
  stays disabled.**
- Before anyone reaches in, arms and elevators rest at the bottom or are pinned.
- Pit rule: one person holds the Driver Station and nobody else touches it.

**Hard-drive check** (after any CAN alert, on the floor with clear space, with a mentor)
- A robot can pass every test at rest and still have this fault. After a repair, drive hard for two
  minutes: fast starts, stops and direction changes. Read the not-enabled count. It must be zero.
- **A clean check on blocks does not clear a CAN alert.**
- With no floor time before the next match, do the wiggle test and the meter test on the pit card, and
  leave the warning up.

**Pre-match line** (10 s, nothing moves): every device present, no bus-off, no unchecked CAN fault
from the last match. It never blocks enabling. It is a check of the bus at rest, and the screen says so.

**Saved fault:** kept through a power cycle only if it happened while enabled and with normal battery
voltage. Otherwise ordinary pit work would set it off and people would learn to ignore it. It is
cleared with an Acknowledge button. With no USB stick it must say "no fault memory", not "clear".

## Later, after the first event

Wiring-order map and break finder (needs two or more missing devices, a hold time, and a signed,
dated note that someone traced the wires), power grouping, correlation with hits and mechanism
position, trends in the log app, and driving on with a device missing. The last one is drive control
and gets its own high-risk phase.

## Pit card: do this now, no code needed

1. Robot on and **disabled**: look at the CANivore's CAN light. Green flashing fast means its terminator is
   on, which is right. Green with two blinks and a pause means it is off, so turn it on in Tuner X. Red
   means no CAN communication.
   ([CTRE's list](https://v6.docs.ctr-electronics.com/en/stable/docs/canivore/canivore-intro.html))
2. Main breaker off, then **unplug the battery**. Leave it unplugged for all the steps below. Measure
   between CANH and CANL **at the CANivore end, with the whole chain still plugged in**. From the middle
   of the chain, a broken wire can still read a perfect 120 ohms.
   - **CANivore bus: about 120 ohms is right.** Two teams report that the CANivore's own terminator
     switches off with the power, so only the one at the far end is measured. Do not add a third one.
   - A bus whose two terminators are always connected: about 60 ohms.
   - Near 0 means a short. An open reading, or one far over 120, means a break or a bad terminator.
   - Write down the reading on a day when the bus works. A change matters more than the number.
3. Keep the meter on, in the same place, while someone moves the harness and turns each module by hand. For last season's
   kind of fault this is the test most likely to find the exact spot.
4. Measure each CAN wire to the frame. It should read open or many thousands of ohms. Under about 3,000
   means a wire or a device touches the frame.
5. Tug every crimp. Sleeve the wire wherever it crosses metal or a moving module.
6. Carry spare CAN jumpers, a terminator, a CANivore and its USB cable.
7. Keep the swerve and the mechanisms on separate buses, so a mechanism short cannot stop the drive.

## Earlier work by others

- Triple Helix 2363's Biocore (open pull requests 55 and 57) is the closest: a background read, bus
  alerts, and a wire-order hint that stays off until someone signs that the order was traced. It has
  no robot test yet either.
- 6328 (2025) reads the CANivore on a background thread every 400 ms.
- **Flashpoint, by team 6829** (BSD-3), is the closest to our wiggle test. It counts dropouts for each
  device, calls it a bus event when at least half the bus drops together, and lets a student mark which
  harness is being moved. It is written for 2026 software. Use the same rules, and its topic names if
  they fit, so its viewer may work with our robot.
- Spectrum 3847 counts a bus as down when more than half its devices stop answering. Its repo has no
  licence, so take ideas and not code.

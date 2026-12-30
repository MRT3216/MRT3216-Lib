# Pit check for the whole robot

Design, Dec 24, 2026. Status: **approved by Dan on Dec 24, 2026, not built**. Do not start until Dan says so.
Phases are in [PLAN.md](../PLAN.md).

## Goal

With the robot on blocks, someone holds both bumper buttons on the controller. The robot tests one part at a time, first the
swerve and then each mechanism, and prints one plain line for each problem:

- WARN Front-left drive: 7.1 A, normally 5.0 A (+42%), both directions. Look for: loose screw rubbing, tight bearing, debris in
  the wheel.
- FAIL Elevator: second motor does not answer. Look for: breaker, power lead, CAN connector.

**Can it cover every mechanism? Yes, in three layers.**

| Layer | What happens | Swerve | Mechanisms |
|---|---|---|---|
| 1. **Look** | Robot disabled, nothing moves. Are all devices there, and do the sensors make sense? | Version 1 | Version 2 |
| 2. **Move** | Each part moves slowly, one at a time. Did it get there? Do both motors work? Fixed limits, no history needed | Version 1 | Version 2. Friction is logged, not judged |
| 3. **Compare** | Is it harder to move than on its own healthy days (its **baseline**)? | Version 1 | Version 3, WARN only |

- **Version 1** is Phase 23: the swerve and the shared safety code. **Version 2** is four small phases: 29 the Look, 30 rollers
  and flywheels, 31 the first part that can fall, 32 pairs of motors and the rest. **Aim for 29 and 30 before the first event.**
  Version 3 comes after it.
- **Not covered:** pneumatics and servos. They print NOT CHECKED until this design is changed.

## Step 0: measure first

**Swerve.** On Testy, on blocks, run each drive at 2 V and 6 V and each steer at 3 V, one at a time, in at least four separate
sessions on different days, hot and cold. Write down the current, speed, motor temperature and date, and how much healthy modules
differ from each other. **The people rules and safety rules 1 to 7 below apply here too.**

Then add a known drag. Fix it in place with the robot disabled, for example a small strap brake that cannot wind up. Measure it
with a spring scale while someone turns the wheel by hand, still disabled. Take the scale away and have everyone step back before
enabling. **Never hold anything against a powered wheel.** **If the change between visits is over about 8%, a fault like the +42%
example at the top cannot be caught reliably: stop and decide again.**

**Before any mechanism moves,** measure how often its torque current really updates (rule 15 needs 50 times a second). **Before
Phase 32,** see how two healthy motors share the work. **Before version 3,** collect five healthy runs on five different days for
each mechanism. **If friction changes over about 15% between days, it is never judged**, only logged. By this rule, neither
mechanism that we have numbers for would be judged. **Never add drag to an arm or elevator.**

## Swerve (version 1)

| Part | What |
|---|---|
| Drives | 6 V forward and reverse, one at a time, with the steer angle held in closed loop |
| Steers | 3 V both ways, one at a time, with the drive coasting (steering turns the drive rotor) |
| Judged | Mean stator current of both directions, and speed (WARN if over 10% slower than the other modules, a starting guess) |
| Compared with | The other three modules, and the robot's own baseline (median, not average) once it has three dates |
| WARN limit for current | More than normal by the largest of: 4 times the usual change between visits, 20%, or 1.0 A. **Before three dates: 40% above the other modules**, because healthy modules are not identical. Starting guesses. Step 0 sets the real ones |
| Time | About 1.5 s each way per motor at steady speed. The whole swerve run stays under 90 s |
| Only a person can see | Two swapped drive motors, because each reports its own sensor. The screen names the wheel that should turn |
| Logged, not judged yet | Coast-down time, how much the current wobbles, volts needed to start turning, motor temperature |

## Mechanisms (versions 2 and 3)

**The Look** (disabled, a few seconds, plus the sensors) is its own command, because normal commands cannot run while disabled.
Its result counts until a device drops off or the code restarts. **Run it with the pins out and everything at rest. If it fails,
no mechanism moves.** A part that has to stay pinned is ticked as pinned on the screen. Its rest angle prints NOT CHECKED, and it
does not move.

- Every motor and encoder answers, second motors included, and none has rebooted since the code started. A hot motor gives a
  different current, so the screen says "let it cool first".
- Every motor that holds something up is set to **brake**, and its soft limits are on. Read only, never written.
- **At rest, does the absolute encoder read its known rest angle?** This finds a skipped tooth or a slipped encoder. One tooth
  works out to 2 to 6° in our example drives. Do not compare it with the motor's own position: after a code restart one is
  normally taken from the other, so they agree.
- With every part at rest or pinned, one person guards the laptop so that nobody enables. Another trips each game-piece sensor and
  switch with a game piece or a stick, **not fingers**. The robot must see it turn on and off, or it says NOT CHECKED. Alone, skip
  this step.

**The Move.** Limits are **starting guesses** from a simulation with assumed weights, gears and 10% change between days. On a
roller or flywheel the sensor is inside the motor, so **on the first runs only a person can see that it spins the wrong way or
that a belt is off**.

| Type | What it does | Finds from run 1 | Finds later, with a baseline | Cannot find |
|---|---|---|---|---|
| **Roller, intake** | 2 V each way, 2 s, empty | Dead, jammed, wrong speed | Belt off or loose wheel: under 60% of normal current. Strong drag, about +60 to 80% | A light rub. Poor grip on a game piece |
| **Flywheel** | About 25 turns/s for 2 s, then coast. Never full speed | Dead motor, slow | Friction and coast time are **logged only** | A set screw that slips only at full torque |
| **Elevator** | Nudge, home, short drop test, then 0.1 to 0.15 m/s over the middle | Reversed or dead motor, does not arrive | Friction, about +60 to 80%. One of two springs broken (guess) | 1 kg of extra weight. Chain slip after the encoder |
| **Arm, wrist** | Same, then about 20°/s over the same angles | Same, and encoder slipping against the motor | Friction, and a weak spring or gas shock | Slip after the encoder |
| **Turret, hood** | Nudge, home, slow sweep both ways | Same as the arm, and a wrong gear ratio | Friction, dragging cables | A bent hood plate |
| **Climber** | **Look only.** By eye: rope, ratchet, wires. **Do not release the ratchet or unwind it** until a mentor has let the tension off | Unplugged device | Nothing | Anything that shows under load |

- **How the slow sweep works.** It uses **torque current**, whose sign follows the direction of the push. Half the difference
  between up and down is friction. Half the sum is the load, such as weight or a weak spring. It reads only the middle 60%, at
  steady speed.
- **Two motors on one gearbox.** One team's second motor did nothing for a whole day before anyone saw it. **FAIL** only when the
  first motor works hard (over 8 A) and the second stays near 0 A (under 0.5 A) for 1.5 s in total. Those are that team's numbers
  for battery current. We would use torque current, so they are a guess. **WARN** under about 25% of the work, or a different
  speed. Judge the share only while the pair draws over about 10 A, moving up or speeding up. Otherwise print NOT CHECKED, because
  two healthy motors differ by a few amps. **Never run one motor of a pair alone:** if it has come off its gear, nothing holds the
  load.
- **How sure are we?** Look and Move: fairly sure, though the limits are guesses. Compare: **not sure**. Three of our 2026 logs,
  not controlled tests, showed friction spreads of 27% (flywheel) and 18% (hood), but only 8% for the hood's load.

## Results and baseline

- Four results: **OK, WARN, FAIL and NOT CHECKED**, with the reason and the normal value. NOT CHECKED never looks like OK. The
  last line says "all OK" only if everything was checked.
- FAIL only for disconnected, wrong way, not moving, jammed, did not arrive, sinks too fast, coast instead of brake, or a dead
  second motor. Friction, load and speed can only WARN.
- **A jammed or not-moving motor is never run again.** Any FAIL while moving ends the whole check at once.
- A friction, speed or low-current WARN runs once more, and only a repeated one is reported. **A load or second-motor WARN is
  never repeated.** The part is lowered and the run ends, because whatever holds it up may be failing.
- **Mechanism WARN limit:** the largest of 4.5 times the usual change, or 25%. "Usual change" is the larger of that mechanism's
  own and all mechanisms together. Judge at most one friction number each, plus one load number if it has weight or a spring. In
  simulation, 8 swerve currents and 16 mechanism numbers, without swerve speed, then gave a false WARN in about 4% of runs.

**Baseline file:** one CSV per robot in that robot's repo, one row per run with its date and a short hardware note. The robot
prints and logs a row, a person pastes the good ones in and commits them. **Start a mechanism's baseline again after changing its
gears, motor, belt, spring or weight.** Log the baseline values used, or a replay will judge differently.

## People rules, every run

This is **high-risk** tier: it moves motors with people close by.

1. **Three jobs, three people.** Fewer than three means Look only. **If an arm or elevator will move, a mentor is there too, as a
   fourth person.** **Disable:** eyes on the robot, does nothing else. Enter to disable, space bar for e-stop. **Buttons:** reads
   the screen aloud and holds the bumpers. **Watcher:** says what moved, and keeps visitors back. On "stop", from anyone, Buttons
   lets go **and** Disable presses Enter.
2. Stable blocks under the four corners of the frame, as wide as possible, all four wheels clear. Check them again after the
   swerve run. The first time, with a mentor and the robot off, strap each mechanism at its highest and farthest check position
   and push the frame gently. If it rocks, use a wider stand or a lower range.
3. Everyone else stands back. Safety glasses for everybody, visitors too. No gloves, loose sleeves or loose hair near the robot.
   Nobody stands in line with a chain, belt or flywheel. Say "enabling" out loud first.
4. **Nobody is within reach of the full travel of any mechanism**, sideways or overhead, even the ones not being tested. Mark it
   on the floor with tape. **If you cannot clear it, do Look only.** Tie the tether to the frame, with slack.
5. **Disable, wait until everything has stopped by eye, then reach in.** A wheel with its belt off can still spin.
6. **Never reach under a raised mechanism, even when disabled.** Disabling can drop a part, or throw it up if it has a spring or
   gas shock. Turning the main breaker off removes the motor brakes too. Lower it or support it first.
7. **Swerve run:** arms and elevators rest at the bottom or are pinned, because zero output may let them fall. **Before the
   mechanism run:** disable, and Disable stays at the laptop. Two people hold the part from the side, the mentor pulls the pin,
   and the two lower it to rest by hand. Count the pins and show them to Disable.
8. **Mechanism run:** every mechanism that this run moves starts at its declared rest position, where it stays by itself with no
   power, with its pin out. A part that has no such position, or is not in this run, stays pinned if it can fall. No game piece
   inside.
9. Before the next teleop enable: all pins out and counted, and hands out. It may move the mechanisms by itself.

**If it stops with something up:** disable, and keep away until it stops moving. Two people hold it from the side, then lower it
or fit its pin or strap. Only then open the main breaker.

**If someone is caught:** disable. Two people move the part by hand, slowly, in whichever direction frees the person: up, down,
sideways or turning it backward. A third gets a mentor and the event's medical staff. **Never enable to free them.** Open the main
breaker only if the motor still pushes after disable and e-stop (space bar), because that also removes the brakes. Practise this
once with a foam tube. **A part that two people cannot move against its brakes is Look only.** *(Our proposal. Check it with a
mentor against FIRST's manual.)*

## Code rules for everything

1. Anything that moves: Utility mode only (called Test mode before 2027), and never once the field system (FMS) has been seen
   since the code started. The Look may run whenever the robot is disabled. After a match the screen says: **"Put every mechanism
   at its rest position, then restart the code."** A restart with an arm in the wrong place gives it a wrong zero.
2. Both bumper buttons held. **The Look never leads into a Move.** Everyone steps back and says "hands clear". A person ticks
   named lines on the screen, once for each run. Swerve: "Wheels off the ground. Mechanisms down or pinned. Everyone back."
   Mechanisms: "Blocks checked. Everything at rest or pinned. Pins out only on parts in this run. No game piece. Full reach
   clear." Then enable, then press. Bumpers already held at enable do nothing. A disable cancels the ticks.
3. The command requires the drive, every mechanism and the superstructure, and cannot be interrupted by another button.
4. **However the check ends, every motor stays at zero output until the robot is disabled.** Without this, letting go would
   restart the default drive command and the arm and elevator, right when a hand may be in the way.
5. **In Utility mode, enabled or disabled, the superstructure sends zero to every mechanism on every loop.** Only a running check
   may move one. Sending *nothing* is not enough: the motor keeps following its last request. In simulation, an elevator goal sent
   while disabled moved it on enable. Requiring the subsystem does not stop code in `periodic()`.
6. Drives go first. Each must reach close to its normal 1 V speed in about half a second, which also shows that its wheel is off
   the ground. No steer runs until all four drives pass. Each steer must also turn freely at 1 V before it gets 3 V. Checking
   whether the *other* wheels move proves nothing: a simulated robot on the floor passed that.
7. Stop a motor that draws high current without turning. Give every ramp a maximum voltage.
8. The check never writes a motor configuration and never blocks enabling.
9. Reset the robot pose afterwards, since spinning wheels on blocks moves the estimate.

**Extra code rules for mechanisms**

10. **Nudge first.** The screen names the part and counts down 3 seconds. The voltage rises slowly from 0 and stops the moment the
    part moves 1 to 2° or 5 mm, or at its declared maximum. A mentor sets that maximum, never the pit. Wrong way or no motion ends
    the check.
11. **Then home:** drive gently into the end stop to find zero, at the lowest voltage that moves it, with a time limit. Skip this
    only if the absolute encoder **turns less than once over the full travel**. If it turns more, it reads the same at several
    heights. Homing uses Phoenix's per-request `IgnoreSoftwareLimits`, so letting go restores the limits. Ending far from the
    expected distance is a FAIL: it may have hit a pin. **Not homed, and no such encoder: no trusted position.** No position goal
    moves that part in any mode until it is homed, or put at rest and the code restarted.
12. **One mechanism moves at a time**, in its declared range, with soft limits on and a time limit. Everything is lowered to rest
    before a normal finish. If a sensor sees a game piece, nothing starts, and a run stops. Feeders stay at zero while a flywheel
    turns.
13. **Every position the check uses must be safe at zero output**, because letting go cuts the power there.
    - **Drop test, once per part, with a mentor and everyone clear.** It is a choice in the check itself, never teleop. It homes,
      raises in 5 cm or 5° steps at check speed, cuts the output, shows the sink speed and waits. Include the worst angle (an arm
      held level). It passes if it moves, up or down, no faster than the sweep speed.
    - **Letting go drops every part at once.** So test every combination that the check uses, together. If two parts could touch
      while sinking, lower the range, or it is Look only. Prefer poses that rest on a stop or pin.
    - **No date for this test in the code: no pose and no sweep.** The date is void after any change to that part's motor, gears,
      belt, spring or weight. Every run also repeats a small one: up 3 to 5 cm or 5°, cut, measure.
14. Every loop, a robot-supplied rule on the logged positions ("the hood moves only with the turret near the center") must be
    true, or everything goes to zero. It answers **no** if a position is not trusted. Before homing, only the declared order
    protects the robot, and a person checks the start pose by eye.
15. Stop if torque current is 5 A away from its last 0.3 s average at steady speed, or if speed falls below half. A reading older
    than 0.1 s also stops it. This is a guess and only a backup. **A current limit does not protect a hand:** two motors at 40 A
    could push with about 630 N (140 lbf) in our example elevator. Keeping people clear is the protection.
16. Every loop, every mechanism device must be connected, fresh and not rebooted, parked parts and second motors included. If not,
    or on a brownout, everything goes to zero and the check ends. The positions of the devices that failed are no longer trusted.
17. After any stop the screen shows STILL MOVING until every logged speed has been zero for 1 second. A device that stopped
    answering counts as moving. Then it shows **PART UP, KEEP AWAY** unless every part is known to be at rest.

## Adding a mechanism

The robot declares data. The Lib does the moving, timing, stopping, judging and printing. A sketch, not compiled, with example
names and numbers:

```java
new PitCheck(bothBumpersHeld, this::stopEverything, allSubsystems,      // rules 2, 4 and 3
    this::clearToMove,                                                  // rule 14
    List.of(                                                            // list order = run order
        MechanismCheck.spin("Intake", intake, Volts.of(2)).ifLow("belt off, loose wheel"),
        MechanismCheck.travel("Turret", turret, Degrees.of(-60), Degrees.of(60), DegreesPerSecond.of(20))
            .maxNudge(Volts.of(0.6)).cannotFall().absoluteOverFullTravel(true),
        MechanismCheck.travel("Hood", hood, Degrees.of(10), Degrees.of(30), DegreesPerSecond.of(5))
            .maxNudge(Volts.of(0.5)).absoluteOverFullTravel(false).stopTested("2027-02-20")  // rule 13
            .hasSpring().ifHigh("bent rail, debris")));                 // a FAIL prints "spring loaded: keep away, get a mentor"
```

- The Phase 24 base class knows each mechanism's name, units, second motors, encoder rest angle and sensors. A mechanism missing
  from this list, or a required value that is not set, prints NOT CHECKED.
- **Order:** flywheel, then the rollers that feed it, then the parts that travel. First the one that can block others. `pose`
  parks one part while another moves, as 3015 does, and follows rule 13 too. The robot repo owns the order.
- **A new mechanism:** Look only first, and fix everything it finds. Next, with a mentor, the drop test and one sweep at half
  speed over a short range. Then the normal check. Friction prints as "learning, 1 of 5 days".

## In the pit

- **Time (estimates):** Look a few seconds plus the sensors, swerve about 50 s, mechanisms 2 to 3 minutes. Blocks and pins take
  longer than the check. **If you queue in under 15 minutes, do Look only.** Set your own number. Never skip a people rule to save
  time. Skipping the check is always allowed.
- A chooser picks swerve, all mechanisms, or one mechanism. Run it all after a match. **After a repair to a mechanism:** a mentor,
  the drop test and a half-speed sweep of that one first.
- This check runs with little load, so **a pass does not clear a CAN alert** (use the [hard-drive
  check](can-health.md#part-3-find-it)) or impact damage.
- Mechanisms at the bottom or pinned, then main breaker off: spin each wheel and roller by hand and feel for drag. Look for
  missing belt teeth, bent shafts, loose bolts and pinched wires. Paint a line across each gear and shaft, to show slip.
- After a match, check motor temperatures in the log or with an IR thermometer. Do not touch a motor first. It can burn.
- **With the robot disabled**, the driver presses every button once and watches the Driver Station. The check does not test
  controllers. Set the heading again afterwards, because one button resets it.
- **Never shoot or feed a game piece in the pit.** Test grip on the practice field: full speed, one person on disable, everyone
  clear before enabling. Roll the piece in from outside the frame, never hold it. Disable and wait to remove it.
- Weekly, battery unplugged and main breaker **on**: at the robot's battery connector, measure red to the frame and black to the
  frame. Each should be over 3,000 ohms. Write it down. A number that falls week by week is the early sign.

## Code needed

PLAN.md lists it in Phases 19, 23, 24 and 29 to 32. Three things must not be missed:

- Every check is tested on a healthy and a broken simulated part. We found a published arm check with pass and fail swapped.
- **Tests must show zero output for:** letting go, bumpers held before enable, an un-homed part, a homing cut short, a reboot
  while moving, a stale reading, a game piece, an unsafe position.
- **Each robot repo** adds the button, the list, the baseline CSV, and rule 5. No check runs on a robot until rule 5 is tested
  there.

## What to expect

- The swerve numbers come from a simulation with **assumed** noise (5 A normal draw, 6% change between visits) and five baseline
  runs. +3 A on one drive (about 19 N of drag at 20 mm radius) is caught about 96% of the time, and +2 A, like the example at the
  top, about 70%. On the first runs +2 A is caught less than half the time.
- A light rub (about +0.8 A) is usually missed. A loose screw that touches nothing is not detected at all. Most runs should find
  nothing wrong. Judging six numbers per motor gives about 7% false alarms per visit. One gives 1.5%. So version 1 judges two.
- **After the first event:** in matches, warn about a dead second motor and log each module's cruising current (coarser: only
  about +8 A in one match, or +5 A over three). Show history per motor in the log web app.

## Earlier work by others

- **Checks of every or nearly every mechanism:** [3015](https://github.com/3015RangerRobotics/2024Public) (2024, MIT) tests each
  one in turn and holds the arm clear while other parts move. [Stryke Force 2767](https://github.com/strykeforce/thirdcoast)
  (library MIT) had them in its robots from 2022 to 2025, and in 2019 [reported](https://www.chiefdelphi.com/t/360662/13) that its
  checks found unplugged encoders and binding. [254](https://github.com/Team254/FRC-2018-Public) (2018, MIT) ran each motor and
  compared the group. [1987](https://github.com/FRCTeam1987/Robot2026) (2026) runs one list with fixed limits.
- **Watch only:** [5000](https://github.com/hammerheads5000/2026Rebuilt) (2026, MIT) has a dashboard button for each mechanism,
  and a person judges. Phase 30 starts like this.
- **Does it help?** A 254 mentor [wrote](https://www.chiefdelphi.com/t/165967/15) that it "may well be the most valuable code you
  write all season", but does not replace inspection. Two posts from 2018, **both from 2767**, say that comparing with earlier
  values found [motors about to fail](https://www.chiefdelphi.com/t/166898/9) and [worn
  motors](https://www.chiefdelphi.com/t/165963/7). Their [2023 notebook](https://github.com/strykeforce/healthcheck-jupyter) (no
  licence) saves and plots runs for a person to judge. We found no public code that judges mechanisms this way.
- **Dead second motor:** [Spectrum](https://github.com/Spectrum3847/2026-FM-SystemCore) (2026) has this alert. We found no team
  licence for Spectrum or 1987, so **ideas only**. Another team [turned off](https://www.chiefdelphi.com/t/166898/11) a two-motor
  comparison: false alarms, no measured normal, and bugs that its author saw later.
- **History:** 3061 [measured](https://github.com/HuskieRobotics/log-analyzer) (MIT) healthy drive motors within 1 to 3 °C of each
  other in a match, but 5 to 7 °C apart between matches, so comparing with the other modules is the better test. [Flashpoint, by
  6829](https://github.com/IgniteRobotics/flashpoint) (BSD-3, beta detection) keeps a history per motor.

## Questions for Dan

The design was approved as written, so the suggested answers stand unless Dan changes them.

1. Who may accept a run into the baseline? Suggested: a mentor or the pit lead, because a bad baseline hides a fault.
2. May arms and elevators move in the pit at all? Suggested: yes, but only with a mentor present, all season. The other choice is
   Look only. **Before Phase 30, read FIRST's current safety manual and the 2027 event rules.** We could not open the manual.
3. Which mechanism goes first? Suggested: a roller, because nothing can fall.

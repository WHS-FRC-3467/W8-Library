# Physics simulation

Simulates the whole robot on the 2026 field in 3D: wheels that slip, walls and bumps, mechanisms with
real friction, and 504 fuel that can be pushed, collected and shot. The robot code runs unchanged.

It is off unless you ask for it. Without `-Pphysics`, nothing here is used.

This is the core of the simulation. Comparing and replaying match logs, tuning autos, trying other designs and the backup
gyro are on the `sim-next` branch. Some numbers below come from those tools, or from tests and autos that are only there or
in the 2026 robot's code.

## Testing autos

```
./gradlew testAutos -Pphysics -Pauto=ExampleLeft,ExampleRight -Pruns=5 -Palliance=blue
```

This runs every auto (or the ones you name) several times without the simulator window, then prints a table and writes
`build/auto-report/report.html`. For each run it shows how much fuel was scored, when the auto finished, what the robot hit,
and how far the pose estimate was from the truth. A map shows where the robot really went.

- The first run starts exactly in place. The others start about 2 cm and 1 degree off, which are ESTIMATES of how well a
  robot gets placed. Shots scatter differently in each run.
- Autos stop after 20 s, like in a match, whether they are done or not.
- `-Pfault=dead-drive` breaks something first. See "Breaking things on purpose".
- It doesn't run in real time, but as fast as the computer can, and several runs at once. Eight runs take about 25 s.
- **The same run always gives exactly the same result**, on a slow or busy computer too. So if a score changes, then something
  in the code did it. Expect other results on another computer or after changing the model, even a little.
- A run that takes longer than 2 minutes is stuck. It is stopped and tried once more, and the table says so. If it gets
  stuck again, or crashes, the report shows the other runs, lists what is missing, and the task fails. What a stuck run
  printed, and what every part of the program was doing, is in `run-<number>-stuck.log`, in the folder of that auto in
  `build/auto-report`. This is rare, about 1 of 300 runs, and we don't know why yet. The second time, not even the
  list of threads was printed, so perhaps the run was done and the process couldn't close. If that is it, the report now keeps
  its results and says "finished, but didn't close by itself".
- "May have missed its settings" means that a simulated motor didn't take its settings after five tries. The robot code keeps trying,
  but it got them late. That happens when the computer is busy, in about 1 of 20 runs. If that run looks odd, run it again by itself.
- Autos are written down for the red alliance, measured from the middle of the field. `AutoUtil.flipPoses` turns them
  around for blue. Everything in the simulation uses the same WPILib 2027 coordinates: x points at the blue alliance.

## Using it

```
./gradlew run -Pphysics     # The simulator
./gradlew test -Pphysics    # All tests, including the physics ones
```

The first time, this downloads the physics engine, [MuJoCo](https://mujoco.org), into Gradle's own
folder and checks that the file is the right one. It works by itself on Windows and Linux (x86-64).
Linux has not been tried yet. On a Mac, install MuJoCo 4.2.0 yourself and set the `MUJOCO_LIBRARY`
environment variable to the path of `libmujoco.dylib`; that has not been tried either.

In AdvantageScope, open a 3D field and add these from `RealOutputs/Physics`:

| Field | What it is |
|---|---|
| `RobotPose` | Where the robot really is. Compare it to the pose estimate |
| `fuel/OnField` | Every fuel on the field |
| `fuel/InRobot` | Every fuel inside the robot |
| `fuel/Held`, `fuel/Scored/BlueHub`, `fuel/Scored/RedHub` | Counts |
| `OtherRobots` | Defenders and partners that are on the field |
| `Match/...` | Match period, hub status and points. See [Match rules](#match-rules) |
| `Battery/...` | Voltage, how much was used, and whether the robot is browned out. See [Battery](#battery) |
| `SkippedSeconds` | Only with `run`, which is in real time. Grows if your computer can't keep up, and then the simulation is slower than real time |

If your computer can't keep up with `run`, lower a `count` in `world-2026.xml` to simulate less fuel.

## Making films

```
./gradlew film -Pphysics -Pscene=cycle
```

plays a ready-made scene and saves it as a GIF in `build/film`. It takes about 10 seconds longer than the
scene itself. The scenes are `drive`, `bump`, `intake`, `shoot`, `defense` and `cycle` (cross the bump, collect, come back
and score). `FilmScenes.java` has them, and adding one is a few lines.

To film something you did yourself in the simulator, record it. Recording starts when the simulator does and
ends when you close it:

```
./gradlew run -Pphysics -Precord
./gradlew film -Pphysics -Precording=build/film/run.physrec -Pstart=12 -Pend=20
```

`testAutos` records the first run of each auto, so autos can be filmed as well:

```
./gradlew testAutos -Pphysics -Pauto=ExampleLeft -Pruns=1
./gradlew film -Pphysics -Precording=build/auto-report/ExampleLeft/run-1.physrec -Pcamera=field -Pout=auto.gif
```

A test can record too: `new PhysicsRecorder(world, path)`, and close it at the end.

| Option | What it does |
|---|---|
| `-Pcamera=follow` | Moves with the robot. Normal for most scenes |
| `-Pcamera=field` | Shows the whole field |
| `-Pcamera=side` | Stands beside the robot's whole path. Normal for `bump` |
| `-Pcamera=shoot` | Stands beside the shot. Normal for `shoot` |
| `-Plookat=-4,-1,1` `-Pdistance=5` `-Pazimuth=90` `-Pelevation=-20` | Change any part of the camera: the point it looks at and how far away it is, in meters, and its direction in degrees. Azimuth 0 looks at the blue alliance and 90 looks to the left of that. Negative elevation looks down |
| `-Pstart=2` `-Pend=5` | Films only this part, in seconds from the start of the recording |
| `-Pspeed=0.25` | Slow motion. **Normally 1: the GIF plays in real time** |
| `-Pwidth=800` `-Pheight=450` `-Pfps=20` | Size in pixels and pictures per second, with their normal values. Lower them if the file is too big |
| `-Pout=bump.gif` | Where to save it |

Solid field parts between the camera and the robot are drawn as glass. If the model file changed after recording,
record again. Films need a graphics card, and have only been tried on Windows with an NVIDIA one.

## How it works

`MotorIOTalonFXSim` looks for a `<motor>` with its own name in the model. If there is one, that motor's
torque goes to MuJoCo, and MuJoCo tells it how the mechanism moved. If there isn't one, the mechanism
uses its ordinary WPILib simulation. Subsystems can't tell the difference.

| File | What it is |
|---|---|
| `field-2026.xml` | Field walls, hubs, bumps, trenches and towers |
| `perry.xml` | The robot: shapes, masses, joints, friction and motors |
| `other-robots.xml` | Defenders and partners |
| `world-2026.xml` | Puts them together, and adds fuel |
| `PhysicsSim.java` | What this robot does with fuel: where the intake grabs it and how the shooter launches it |
| `TalonFXModel.java` | What a Talon FX does with each control request |
| `frc.lib.physics` | Works for any robot and game. `Hopper` holds pieces inside the robot |
| `FilmMaker.java`, `FilmScenes.java` | Films. They are with the tests, so they never get deployed |

**Why not Phoenix's own simulation of the Talon FX?** It always runs in real time, even if the clock of the simulation doesn't. So
results depended on how busy the computer was. `TalonFXModel` does the same calculations in step with the physics. `TalonFXModelTest`
compares it with Phoenix's: they agree within 5 %. It knows the control requests that `MotorIO` uses. A new one has to be added there.

With physics on, mechanisms use the real robot's gains instead of the simulation ones
(`Constants.useRealTuning()`), because the simulated mechanisms behave like the real ones.

## Fuel inside the robot

There are two ways. Normally, fuel disappears into the intake and reappears at the shooter 17 times per second.
To keep fuel real inside the robot instead:

```
./gradlew run -Pphysics -PphysicsHopper=real
```

It works for `test`, `testAutos` and `recordScene` too. The intake roller then pulls fuel over the
bumper, it piles up in the hopper, the indexer and tower rollers carry it up, and when it touches the flywheel
`PhysicsSim` calculates the shot. Nothing in the code sets how much fits or how fast it feeds: that comes from the
positions, sizes and gear ratios of the rollers and walls in `perry.xml`, which are from the robot's CAD, and from
the motors.

**It takes more computing time than the simple way**, about twice as much per step while collecting a lot of fuel. That
only matters for `run`.

What it gives:

| | Simulated | Real robot |
|---|---|---|
| Fuel that fits | About 15 with the intake in, 40 to 50 with it out | Not measured |
| Fuel per second, from a full hopper | 18 to 25 over the first 1.5 s | About 18 in the middle of a burst, from the current of the flywheel. An ESTIMATE |
| Tower and indexer speed while shooting, with a fresh battery | About 215 and 390 rad/s | 207 and 394 rad/s in three autos |

In teleop, the real rollers only do about 180 and 335 rad/s. That is because the battery is down to 9.6 V while shooting then, and
10.8 V in autos: both rollers run as fast as the voltage lets them.

**Retract the intake while shooting, not before.** With 45 fuel inside, the hopper only has room for them while the intake is out.
Retracting first pushes about 10 out over the top. In logs, the real robot always kept its intake out until about half a second after it
started shooting. `CollectAndShootLeft` with cameras, eight runs each:

| | Fuel scored |
|---|---|
| Retracts right after collecting | 29 on average, 27 to 31 |
| Retracts 0.6 s after it starts shooting | 36 on average, 33 to 39 |

**It does not predict jams.** Real fuel is squeezed by up to 2 cm, and foam that squeezes, grips and tears isn't
simulated. Fuel does sometimes get stuck in the simulation, mostly behind the intake as it slides in. That says
nothing about the real robot. Ejecting a full hopper can jam too, when fuel wedges itself across the opening. The softness and grip of the rollers are ESTIMATES. Feed rate hardly changes with
them, but roller speeds do.

The intake's roller gets 80 A whenever it is on, so a jam is easy to see in LOGS: it turns slower than 30 rad/s for at least 0.2 s, not counting
the first 0.4 s.

| | Real, five matches | Simulated |
|---|---|---|
| Time with the roller on | 445 s | 720 s |
| Jams | 10 | 0 |
| Length: half are shorter than / longest | 0.35 / 1.3 s | |
| Speed: slower 5 % / 50 % of the time | 99 / 183 rad/s | 176 / 223 rad/s |

So the simulated intake is too good. To see what jams would do, `-Pfault=intake-jams` stops the roller at random, as often and
for as long as in those logs. It doesn't know what causes a jam, so it can't tell you whether another intake would jam less. `CollectAndShootLeft` and
`CollectAndShootRight` score the same with it (34 and 31 fuel, 16 runs each), because the jams are short.

**How it stays fast.** All fuel in a full hopper touches the robot and other fuel, so the solver has to work it out
together with the wheels. Three things keep that cheap. They apply only to the real way:

- Packed fuel is replaced by stand-ins that look and weigh the same but can't turn (`world-2026-hopper.xml` and
  `Hopper.java`). Everything else about them is still physical: they have weight, fall, bounce, slide, push on each
  other and the robot, and are moved by friction with the rollers. What isn't: they never roll, and slide over each
  other without friction. Where fuel rolls in and out over the bumper, it stays normal, or it would get stuck there.
- `impratio` is 1 instead of 10, so the solver needs less than half as many iterations. Driving without fuel ends up
  within 3 cm of where it does with 10, after about 5 m with quick stops and turns.
- The sides of the intake end just above fuel on the floor, and its roller is softer. They used to ride up on fuel,
  which lifted the back wheels completely off the floor for much of a drive.

MuJoCo also uses two extra threads then, because piles of fuel that don't touch the robot can be worked out separately.

The `<equality>` constraints that gear rollers together are not worth replacing: without them, steps get only about
10% faster. A pyramidal friction cone is faster too, but then the wheels creep.

**Another robot** needs walls and rollers of the class `inside`, an `<equality>` for rollers that are geared
together, and its own `hopperSpace`, `packedSpace` and `preloadSpace` in `PhysicsSim`. Make walls thicker than they
are, on the outside, so fuel can't be pushed through them.

## Getting stuck on fuel

This was a real problem in 2026. In logs of five matches, the gyro shows the robot riding up on fuel 15 times. The same
rule finds it in the simulation: a tilt of more than 4 degrees for at least 0.2 s, away from the bumps.

| Driving faster than 1 m/s with the intake out | Real | Simulated, real hopper |
|---|---|---|
| Middle of the field: time, tilts | 3.3 min, 8 | 22.5 min, 51 |
| Tilts per minute | 2.4 | 2.3 |
| Length: half are longer than / 1 in 10 / longest | 1.1 / 2.4 / 2.4 s | 1.3 / 5.2 / 22 s |
| Angle: half are more than / 1 in 10 / most | 13 / 18 / 18 degrees | 12 / 16 / 21 degrees |

**This isn't a prediction: the grip of the bumpers on fuel was picked to match the number of tilts.** That grip is 1.1. It used to be 0.4, the same as
the smooth walls of the hopper, and then the robot tilted only 0.2 times per minute, because it pushed fuel aside. The lengths and angles were not used
to pick it, but came out about right. Eight real tilts are few: the real average could be anything from 1 to 5 per minute.

The longest simulated ones are longer, perhaps because the simulated driver never backs off. It drove to random places at 1.2 to 3 m/s, 32 times for 60 s.

With this grip, `CollectAndShootLeft` and `CollectAndShootRight` score about the same with cameras (33 and 33 fuel, before 34 and 32, 16 runs each).
Without cameras they score less (19 and 23, before 24 and 26), because rubbing against fuel makes the robot lose track of its position.

**Near the depots**, the grip of the bumpers hardly matters. The simulated robot tilted 11.9 times per minute there (60 drives; with the old grip 13.6), half of them longer than
0.5 s and more than 9 degrees. Real robots tilted 6 times in about a minute, so the real average could be anything from 2 to 13. The simulation is at the high end of that.

**The two longest cases.** The table leaves out places near the Hubs and bumps, and two autos ended there. In both, the robot was still
stuck when auto ended.

- **Hopper Qualification 5:** stuck from 3.3 s, tilted 9 degrees on flat carpet in front of the blue Hub, three wheels spinning freely.
  Replaying the match doesn't show this. We put 80 fuel in front of the Hub, a guess from the video of another match, and started the robot where cameras saw it at 2.9 s. In 1 of 18 tries, it got stuck from 3.3 s until the end, with about 6 fuel under it
  and tilted 9 degrees too, but 1.7 m farther along. When all fuel on the field was taken away, it was free after 0.4 s, so fuel held it.
  **The video of this match shows that the guess was wrong.** There was no pile at the Hub: the robot drove onto the corner of the
  fuel in the middle of the field while it turned, and slid to the Hub on top of what came loose. So this shows that fuel can hold the robot, not how it got stuck there.

  We then replayed it with the fuel where it was before the match, steering the robot along its path in the video until 3.9 s. **The simulated robot
  never got stuck on fuel**, in 8 tries: it stayed level and pushed the fuel aside.
  - In the video and the gyro, the side away from the camera stays up while the robot turns 90 degrees, so something under that side holds it up.
  - The bar under the intake, which the real robot doesn't have, keeps fuel out. Without it, 1 of 24 tries rode up on the fuel, for 4 s. The lower
    floor and intake sides from CAD made no difference by themselves.
  - With 4 to 8 fuel put under the right side at 3.3 s, the robot was off them again after about 1 s in all 24 tries. The real one was held for 16.7 s.

  Those tries were with the old grip of the bumpers. With 1.1, it didn't get stuck in 24 other tries either, and with 6 fuel put under it, 3 of 8 took more than
  2 s to come off, the longest 8 s. **So don't trust the simulation to say how long a robot stays stuck.**
- **Hopper Qualification 37:** stuck from 3.6 s, tilted 14 degrees on the bump beside the red Hub, at the end of a pile of fuel. The simulated robot
  gets stuck in nearly the same place from 3.7 s in 12 of 16 replays. The real one was free after 3.3 s, but 10 of these 12 were still stuck when the replay ended, 3.8 s later.
  With the old grip it was 11 of 16, and it usually came free after 4 to 6 s. In 6 of 8 of those that were tried again without fuel from 4.3 s on, that hardly changed. So there it is mostly the bump and the Hub that hold it, not fuel.

**What was tried and left out.** In the CAD model, the floor of the robot is 38 mm up, not 78, and the ends of the intake's sides
are lower. With them, the robot tilted 1.3 to 1.4 times per minute in the middle, which is no closer to the logs, but
eight real tilts can't really tell these apart. Removing the bar under the intake, which the real
robot doesn't have, made it tilt about five times as often in 30 drives, and it collected less. These are from before the grip of the wheels and bumpers was changed.

With the bumpers at 1.1, these were tried too:

- A bar that gives way: the robot collected 20 % less, and Qualification 5 didn't change.
- Softer fuel: no clear difference.
- More grip between fuel and the carpet (0.9, not 0.6): the only one that got the robot stuck in Qualification 5, for up to 7 s. But it then tilted 54 times per
  minute, and hardly got anywhere.

## Match rules

Fuel only earns points in an active hub, by the 2026 rules in `MatchRules.java`. Fuel that earns nothing still
goes through the hub and comes back out. `MatchSim.java` connects the rules to the simulated driver station.

| Field in `RealOutputs/Physics/Match` | What it is |
|---|---|
| `Period` | `AUTO`, `TRANSITION`, `SHIFT_1` to `SHIFT_4`, `END_GAME`, and so on |
| `SecondsLeft` | Time left in auto or teleop, or -1 without a match clock |
| `SecondsToNextShift` | Or -1 if there isn't another one |
| `BlueHub`, `RedHub` | `ACTIVE`, `INACTIVE`, or `STILL_COUNTING` for 3 seconds after it deactivates |
| `BluePoints`, `RedPoints` | Points from fuel. `fuel/Scored` still counts all fuel, active or not |
| `FirstInactive` | Whose hub is inactive in shifts 1 and 3, once that is decided |

**Without a match clock** (just enabling the robot, and most tests), the period is `PRACTICE`: both hubs are
active and all fuel counts.

**To run a match**, use the driver station's practice mode. In the simulator's own window, type a match time
before enabling: 20 for auto, then disable, then 140 for teleop. To try one part of a match, type less time.
Disabling the robot in teleop ends the match.

**Game data.** When teleop starts, the simulation sends the robot `R` or `B`, whichever alliance's hub is
inactive first, like the real field. That is whoever scored more in auto, or random in a tie. To choose it
yourself, type `R` or `B` as the game data. The simulation then uses yours and never overwrites it.

Climbing, ranking points and fouls aren't scored.

## Battery

The simulated motors share one battery. Its voltage drops as they draw more current, and slowly for good as it
empties, by 1.4 V over a match.

The real 2026 robot **browned out** in every match we looked at: the voltage was below 6.75 V, and the motors turned
off for about a tenth of a second. Because they are in brake mode, each time costs about 1 m/s. The simulated motors
turn off in the same way, but **much less often**: the real robot browned out in 20 of 46 recordings, the simulated one in
1 of them, because it draws less current when it accelerates hard. So a robot that is fine in the simulator can still
brown out on the field. How long the motors stay off was measured with a roboRIO 2; Systemcore may be different.

The simulator starts with a full battery. To practice with the battery as it is at the end of a match, call
`physicsSim.getBattery().setUsedAmpHours(7.0)`. For a different battery, change the `BATTERY_` numbers in
`PhysicsSim.java`. They were fitted to three matches. In two others, the voltage calculated from the real currents
was 0.6 V off on average (RMS).

Things that aren't a motor in the model use nothing, unless you add them with `setOtherLoad`.

## Cameras

```
./gradlew run -Pphysics -PphysicsVision
./gradlew testAutos -Pphysics -PphysicsVision
```

Without `-PphysicsVision` there are no cameras, and the pose estimate drifts like odometry does. With it, four cameras look
at AprilTags from where the robot really is, tilt included, and the real `VisionSubsystem` corrects the pose estimate.
`Physics/VisionMilliseconds` is how long that takes each robot loop.

Two autos that drive through the trench or over the bump and back, `CollectAndShootLeft` and `CollectAndShootRight`:

| | Fuel scored, of 50, left / right | Position error at the end |
|---|---|---|
| Simple hopper, with cameras, 24 runs | 50 / 50 every time | 1 to 2 cm |
| Simple hopper, without | 46 / 41 on average, 5 at worst | |
| Real hopper, with cameras, 16 runs | 34 / 31 on average | 1 to 2 cm |

The estimate is still 30 to 70 cm off for about half a second in nearly every run. On the left, that is always at 2.0 to 2.5 s: the robot brakes from 3 m/s
while turning 90 degrees toward the fuel, and slides at 1.6 m/s while its wheels turn at 0.9. Braking earlier or turning
later would avoid it.

How the cameras compare to the real ones, from LOGS of five matches:

- **Frame rate:** 10 per second. `VisionConstants` says 22.
- **Delay:** frames say they were captured 0.055 to 0.100 s later than they were, 0.086 s on average. That is when headings from
  the cameras fit the gyro best. `VisionSubsystem` subtracts 0.08 s, which is close. Then it takes about 0.1 s more until the robot has them. Each run gets a different error.
- **Size of the picture:** tags were found up to 35 degrees to the side. That fits 1280 x 800 pixels with a focal length of 880. **The
  calibrations in `VisionConstants` don't fit these pictures**: with them, the cameras could only see 22 degrees to most sides.
- **Noise:** 0.07 pixels in each corner. Then poses jump around about as much as the real ones when the robot stands still: 0.4 to 0.5 cm for
  the front cameras with two tags, and 2 cm for the side cameras.
- **Blur:** the faster the robot turns, the more pictures have no tags: 0.3 % when it stands still, 15 % at most.
- Tags are placed about 3 mm wrong, and cameras are mounted and calibrated slightly wrong. These are ESTIMATES.
- The field, fuel and other robots block the view. Our own robot never does.

The simulated pictures go through the robot's own `VisionSubsystem`, in autos too. The real cameras are still turned off in
`RobotContainer`.

## Breaking things on purpose

Robots break in matches. To see how the code copes, pick something with the `Physics/Fault` chooser on the
dashboard while the simulator runs, and pick "None" to repair it. To see whether an auto still works:

```
./gradlew testAutos -Pphysics -Pauto=ExampleLeft -Pfault=dead-drive
```

There, it breaks at the moment the auto starts, and the report names it.

| `-Pfault=` | What happens |
|---|---|
| `dead-drive`, `dead-steer` | That front left motor makes no torque |
| `dead-flywheel`, `dead-indexer` | The same for these mechanisms |
| `stiff-drive` | The front left wheel has 5 times as much friction |
| `stiff-intake` | The intake is jammed |
| `intake-jams` | Fuel stops the intake's roller now and then, as often as in match logs |
| `slippery-wheel` | The front left wheel has a fifth of its grip |
| `weak-battery` | As empty as after a match, and its voltage drops 1.6 times as much per amp |
| `gyro-lost` | The gyro stops answering, so that only the wheels tell where the robot is heading |
| `gyro-reboot` | The Pigeon loses power for 1 s, and then counts from zero |
| `gyro-drift` | The gyro turns 1 degree per second by itself. Repairing it also corrects its past error |

How bad they are is an ESTIMATE, except for `intake-jams`. The list is in `FaultChooser.java`, and a new one takes one line there. Tests can
break any motor with `Faults.java`.

A dead motor is one whose gear came loose: its controller still answers, so the code gets no "disconnected" alert.
A motor that lost power would give that alert on the real robot, which is not simulated. The alert for having no
gyro at all is turned off in every simulation, in `Drive.java`.

## Other robots

Up to three other robots can push us around. There are none until you turn them on, with the
`Physics/Other Robot 1` (2, 3) choosers next to the auto chooser on the dashboard:

| Choice | What it does |
|---|---|
| Stand still | Brakes. It can be pushed |
| Defend our hub | Gets between us and our hub, and pushes us away |
| Drive back and forth over the bump | A partner to stay out of the way of |
| Second controller (port 1) | Someone else drives it, field-relative, like our robot |

They only move while the robot is enabled. If one gets stuck or tips over, turn it off and on again.

From Java, for example in a test:

```java
OtherRobot defender = sim.getOtherRobots().addDefender(new Pose2d(-5.3, 0.0, Rotation2d.PI));
sim.getOtherRobots().add(pose, OtherRobotBehaviors.loop(List.of(pose1, pose2), 3.0));
```

They are 60 kg boxes without wheels. What their tires would do is one force and one torque, never more than
tires with a coefficient of friction of 0.8, like ours, could grip with the weight that is on them at that moment. So:

- Pushing one that stands still takes about 460 N. Our robot can: it reaches 1.5 m/s after a second when told to do 2.
- When a defender pushes back, either robot can win. Bumpers rub, which lifts one robot a little and presses
  the other down, and the one that is pressed down has more grip.
- They don't see obstacles, break the pinning rule, and react faster than people do.

Waiting ones cost almost nothing. Driving through fuel is what takes time: a physics step, which must take less
than 1 ms, took 0.18 ms with one robot plowing through the middle of the field and 0.3 ms with three.

## Changing things

**A new mechanism.** In the robot's file, add a `<body>` with a `<joint>`, then a `<motor>` with the same
name as the mechanism's `MotorIOTalonFXSim`. No Java is needed. The comments at the top of `perry.xml`
explain units and directions. One thing is missing: a simulated absolute encoder (CANcoder) on a rotary mechanism still
follows the ordinary simulation in `RotaryActuatorSim`. No mechanism has one yet.

**A new robot.** Copy `perry.xml`, change it, and include it in the world file.

**A new game.** Write a new field and world file. Then change `PhysicsSim` to describe the new game pieces,
intakes and goals, and `MatchRules` and `MatchSim` for the new scoring. `GamePieces` handles
pieces that are taken in, held, launched and scored.

**A new version of MuJoCo.** Run `mujoco_layout.py` on the new version's headers, copy the numbers it prints
into `MuJoCo.java`, `FilmRenderer.java` and `FilmGlass.java`, and update the version and checksums in `physics.gradle`.

To look at a model without running robot code, drag its XML file into MuJoCo's `simulate` program.

## How close is it to the real robot?

`LogComparisonTest` gives the robot code the goals from real 2026 matches and compares the movement.
Friction and inertia were fitted to those same matches, so this shows that the model fits, not that it
predicts something new.

| Mechanism | Average difference |
|---|---|
| Flywheel | 0.3 to 0.5 rotations per second, spinning up and shooting |
| Hood | 0.2 to 0.5 degrees |
| Intake extension | 1.2 to 3.4 cm |

`DriveComparisonTest` does the same for driving, on an empty floor. Three of its four recordings are from matches
that weren't used to fit the battery:

| Driving | Average difference in speed | In battery voltage |
|---|---|---|
| Start of an auto (two recordings) | 0.2 m/s | 0.4 to 0.5 V |
| Ten seconds of teleop | 0.5 m/s | 0.7 to 0.8 V |
| Launch in teleop | 0.7 to 0.8 m/s | 0.8 to 0.9 V |

Other checks, done by hand:

- The robot crosses the bump like in the logs, tilting 17 to 20 degrees (real: 15 to 19).
- With the real robot's shot table, 24 of 24 shots score at each distance from 2.5 to 4 m, and 20 of 24 at 4.5 m.

Don't trust it for:

- **Hard driving in teleop.** The simulated robot is still faster than the real one. Something slows the real robot by
  about 100 N more in teleop than in auto. It might be fuel in front of it, or the carpet; logs can't tell.
- **Steering in detail.** The simulated steering motors shake at the real robot's gains, which the real ones don't
  do. This makes wheels slip more in hard launches.
- **Jams.** See "Fuel inside the robot".
- **Exact shot accuracy.** How much shots vary is a guess, and so is how fuel comes out of the hub.
- **Small wheel slips.** The grip of 0.8 was measured while all wheels slid at more than 0.6 m/s. With less slip than that,
  the real wheels seem to push less, but the simulated ones push just as hard.
- **How a full hopper affects tipping and turning, with the simple hopper.** Held fuel adds its weight at the robot's
  center of mass, not where the hopper is, and doesn't add yaw inertia. The real hopper gets both right.
- **Climbing.** The tower is only an obstacle.

Values marked ESTIMATE in `perry.xml` and `PhysicsSim.java` are the ones worth measuring next.
[MEASURING.md](MEASURING.md) has a short test for each, and lists what match logs can and can't tell.

## Why MuJoCo?

- [maple-sim](https://github.com/Shenzhen-Robotics-Alliance/maple-sim) is made for FRC and is easier to add to
  a drivetrain, but it is 2D: no bumps, tipping or flying through 3D space with contact. When this was written
  its release didn't support WPILib 2027 yet.
- Jolt has Java bindings and handles many objects well, but we found no way to read joint positions and speeds
  through them, which motors need.
- Other FRC projects run a physics engine as a separate program. This one runs inside robot code, so there is
  nothing extra to start.

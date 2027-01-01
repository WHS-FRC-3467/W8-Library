# Measuring the robot

Some numbers in the model of the robot (`perry.xml`) are guesses, because match logs can't tell us what they are. Each
test below replaces one guess. Every test takes less than 10 minutes with the robot ready, and none needs special tools.

Do each test **three times** and use the average. Also write down the date, whether the hopper was empty, and whether
the battery and bumpers were on. Weigh the robot the same way (`M` below, in kg): the model is 65 kg **without fuel**.

After changing a value, replace ESTIMATE in its comment by MEASURED, and run
`./gradlew test -Pphysics --tests '*PhysicsSimTest' --tests '*DriveComparisonTest'`.

## What logs could and couldn't tell

| Value | From logs of five matches | Still worth measuring? |
|---|---|---|
| Wheel grip | 0.80, between 0.74 and 0.87 in each match | Yes, as a check (test 1) |
| Height of the center of mass | No. The gyro shows no pitch when accelerating, because nothing on the robot is springy | **Yes, first** (test 2) |
| Yaw inertia | No. Speeding up suggests 10 kg m², slowing down 0, because the wheels slip while turning | **Yes** (test 3) |
| Rolling resistance | Roughly. It differs too much between matches, and there is little steady driving | Yes (test 4) |
| Battery resistance | Yes, 0.016 to 0.019 ohm, see below | No |
| Feed rate | Only if we know how much energy each fuel takes from the flywheel, which is itself calculated | **Yes** (test 5) |
| Softness and grip of rollers | No | Yes (test 6) |
| Wheel radius | No. The robot rarely drives steadily while it sees tags | Yes (test 7) |

**Why the battery in the model is stronger than the real one.** In the logs it acts like 12.5 V, 0.017 ohm and 0.3 V per amp
hour. The model uses 12.2 V, 0.013 ohm and 0.2 V per amp hour. With the real numbers, `DriveComparisonTest` gets worse:
the voltage drops to 4.5 V where the real robot's lowest was 6.6 V. So the simulated drive motors probably draw too much
from the battery in hard launches. Fix that before changing the battery.

## 1. Wheel grip

*Tools: field carpet, a strap, a crane or luggage scale for at least 70 kg, three people.*

1. Robot off, on carpet, wheels all pointing the same way. Hook the strap low, near the floor, on the middle of a side,
   so that you pull **across** the wheels. They can't roll that way, only slide.
2. Pull slowly and level. Keep hands and feet away from the wheels.
3. Write down the highest reading before it moves, and the reading while it slides (`P`, in kg).

**grip = P / M**, using the sliding reading. Put it in `perry.xml`, class `wheel`, first number of `friction`. Write down the
other one too: if it is much higher, tell whoever works on the model, which only has one number for both.

## 2. Height of the center of mass

*Tools: two bathroom scales, a tape measure, blocks about 15 cm high. Two people.*

1. Robot off, intake in, hopper empty. Put the front wheels on the scales, and the back wheels on something as high as the
   scales. Write down the sum of the scales, `A` (kg).
2. Lift the back wheels onto the blocks. Block the back wheels so they can't roll, but leave the front ones free.
   One person holds the robot ready to catch it, without pushing on it. Write down the sum, `B` (kg), and how much higher
   the back wheels are now, `H` (m).

The wheels are `W` = 0.559 m apart, front to back, and have a radius of 0.051 m. Then

**height = 0.051 + (B - A) / M × W / tan(angle)**, where **sin(angle) = H / W**

For example: M = 65, H = 0.15, B - A = 5.5 kg gives an angle of 15.6° and 0.051 + 0.0846 × 0.559 / 0.279 = 0.22 m. One kg of
error changes the height by 3 cm, so read the scales carefully.

Try it with `-Pchange=centerOfMass=...` (see the README). To keep it, change the frame's `<inertial pos="x y z">` in
`perry.xml`: the frame is only 50.3 of the 65 kg, so **new z = 0.20 + (height - 0.22) × 65 / 50.3**.

`A` also tells how far forward it is: **x = (A / M - 0.5) × W**, from the middle of the robot.

## 3. Yaw inertia

*Tools: robot on blocks first, then on open carpet; a programmer. Everyone stays 2 m away.*

1. Write a test command that points all wheels along the circle around the robot's middle, waits half a second, and then
   gives all four drive motors the same torque current (`TorqueCurrentFOC`) for 0.4 s. Try it on blocks.
2. On carpet, run it with 20 A, then with 35 A. More than that makes the wheels slip.
3. In AdvantageScope, look at the gyro's yaw velocity. Write down how much it rose between 0.1 and 0.3 s after the
   start, divided by 0.2 s: `a20` and `a35` (rad/s²).

**inertia = 3.64 × (35 - 20) / (a35 - a20) - 0.4**, in kg m²

3.64 N m per amp is 4 wheels × 0.0197 N m/A × gear ratio 6 / 0.0514 m × 0.395 m from the middle. Using two currents cancels
friction. The 0.4 is what the motors' own rotors add. In `perry.xml`, add **inertia - 8.5** to the last number of the
frame's `diaginertia`.

## 4. Rolling resistance

*Tools: 8 m of open carpet.*

1. Drive straight at a steady 1 m/s, then at a steady 3 m/s, both ways, a few seconds each.
2. From the log, write down the average drive **stator** current of the four motors while the speed is steady: `I1`, `I3` (A).

The wheels turn at 19.5 and 58.4 rad/s, and each amp is 0.118 N m at the wheel. In class `wheel`:

**damping = 0.118 × (I3 - I1) / 38.9**, and **frictionloss = 0.118 × I1 - 19.5 × damping**

## 5. Feed rate

*Tools: a phone that films in slow motion (240 frames per second), at least 24 fuel, the hub or a net.*

1. Fill the hopper with a counted number of fuel, `N`. Spin up, then film from the side while shooting all of them.
2. Count the frames between the first and the last fuel leaving the hood, `F`.

**fuel per second = (N - 1) × 240 / F**

This is `FUEL_PER_SECOND` in `PhysicsSim.java`, for the simple hopper. If the simulated real hopper is faster or slower than
this, its rollers need work (test 6). Keep the log too: with a known `N`, it tells how much energy each fuel takes
from the flywheel, and then old match logs give the feed rate of every match.

## 6. Softness and grip of fuel

*Tools: a kitchen scale, a ruler, a luggage scale, one roller off the robot or an open hopper.*

1. Softness: put fuel on the kitchen scale and press it with a flat board until it is 10 mm thinner. Write down the reading in
   kg, `K`. **Stiffness k = K × 9.81 / 10**, in N per mm. The model has 2. In class `inside`, change the first number of `solref`
   to **0.03 × sqrt(2 / k)**.
2. Grip: lock a roller, lay fuel on it, and press down with a known weight `Q` (kg). Pull the fuel sideways with
   the luggage scale until it slides, without letting it roll: `P` (kg). **friction = P / Q**, in class `grip`.
3. Do the same on a bumper. That is the `friction` of the four bumper shapes of class `inside`, now 1.1. It decides how often the robot rides up on fuel.

## 7. Wheel radius

*Tools: tape measure, tape.*

Wheels wear down, and two different values were in the robot's code during one event: 1.988 in in the first two of the five
matches and 2.022 in after that. The model uses 2.022.

1. Point all wheels straight ahead. With the robot disabled and the motors in coast, push it exactly 5 m along a tape measure.
2. Write down how far each drive position changed in the log, in radians, and average the four: `Q`.

**radius = 5 / Q**, in m. Change it in `TunerConstants.java` **and** in both `size` numbers in `perry.xml`.

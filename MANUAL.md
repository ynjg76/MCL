# Pinnacle Robot Setup Manual

Do the parts in order. Each one depends on the one before it: PID can't fix bad odometry, and MCL can't fix it either.

1. [Before you start](#1-before-you-start)
2. [Using the brain screen](#2-using-the-brain-screen)
3. [Drivetrain](#3-drivetrain)
4. [Odometry](#4-odometry)
5. [PID tuning](#5-pid-tuning)
6. [Distance sensors and MCL](#6-distance-sensors-and-mcl)
7. [Writing autons](#7-writing-autons)
8. [Lift and claw](#8-lift-and-claw)
9. [Competition day](#9-competition-day)
10. [Troubleshooting](#10-troubleshooting)

---

## 1. Before you start

**You only need two files.**

| File | What's in it |
|---|---|
| [include/config.hpp](include/config.hpp) | Every number about the robot and field. Values marked `MEASURE` are placeholders you must replace. |
| [src/autons.cpp](src/autons.cpp) | Your auton paths and the program list |

**After every edit, upload again.** In VS Code: PROS sidebar > **Build & Upload**.

**Keep the robot still for about 3 seconds each time the program starts.** The inertial sensor is calibrating, and moving it makes the heading drift.

**You need:** a tape measure, field tiles, a charged battery, and a microSD card (FAT32) for saving PID gains.

### Directions used everywhere

- **Tracking center:** the point the robot spins around. All offsets are measured from here, in inches. Side to side, it's halfway between the left and right wheels. Front to back, start with halfway between the front and back axles. Part 4.4 finds the exact spot.
- **On the robot:** right is +x, forward is +y.
- **On the field:** (0, 0) is the center. Stand with the red drivers on your left: right is +x, away from you is +y.
- **Heading:** 0 faces +y, and clockwise is positive. So 90 faces +x, 180 faces -y, and 270 faces -x.

---

## 2. Using the brain screen

| Screen | Tap | Controller |
|---|---|---|
| Menu | A program, then **START** (3 second countdown) or **DRIVE** | Left/right arrows, then **A** (no countdown) or **X** |
| Countdown | **CANCEL** | **A** |
| Program running | **STOP** | **A** |
| Stopped | **MENU** or **DRIVE** | **B** or **X** |
| Driving | **MENU**, then **LEAVE** within 4 seconds (**KEEP DRIVING** cancels) | None |

Blue programs are for matches and stop at their time limit. Gray programs are tools with no time limit, and sit on their own row at the bottom.

The dashboard shows position, distance sensors and motor heat in every program.

**Motor heat:** green is under 45 C, amber is 45 to 54, and red is 55 or more. Motors cut their own power at 55 C, so let red motors cool before tuning anything. Gray `--` means unplugged.

---

## 3. Drivetrain

**Already filled in, but worth checking:** wheel diameter 3.25, track width 9.5, 450 rpm. Track width is from the center of the left wheels to the center of the right wheels.

1. **Set the motor ports.** Fill in `LEFT_DRIVE_PORTS` and `RIGHT_DRIVE_PORTS`: the two 11W blue motors first, the 5.5W motor **third**.
2. **Find the motor directions.** Prop the wheels off the ground and open **Devices** on the brain. Roll each side forward by hand and watch each motor's position.
   - Goes up: positive port
   - Goes down: negative port
3. **Set the sensor ports:** `IMU_PORT`, `VERTICAL_ROTATION_PORT` and `HORIZONTAL_ROTATION_PORT`.
4. **Test with the wheels still up.** Upload, wait for calibration, and tap **DRIVE**.
   - Left stick up: both sides spin forward.
   - Right stick right: left side forward, right side backward.
5. **Drive on the floor** for a minute, then check the motor heat. One motor much hotter than the others usually means a wrong sign, a wrong gear ratio or friction.

> A wrong sign makes motors on the same side fight each other. Fix it before driving on the floor.

---

## 4. Odometry

Run **Sensor Test** for all of this and read the `odom` line. MCL never changes that line in this program.

**To zero it:** **STOP** > **MENU** > **START**. It always starts at x = -23.40, y = -46.80, heading 0. Work out each *change* from those numbers.

### 4.1 Directions

- Push the robot **forward**: y must go **up**. If not, flip the sign of `VERTICAL_ROTATION_PORT`.
- Push the robot **right**: x must go **up**. If not, flip the sign of `HORIZONTAL_ROTATION_PORT`.
- Turn it **clockwise**: heading must go **up**.

### 4.2 Inertial sensor

1. Line the robot up against a straight edge and zero it.
2. Turn **exactly 10 full turns clockwise**, ending against the same edge.
3. Calculate:

```
new IMU_SCALE = old IMU_SCALE x 3600 / heading change shown
```

**If you add a second inertial sensor,** calibrate each one alone. Leave `SECOND_IMU_PORT` at 0 and measure the first. Then put the second one's port in `IMU_PORT` with `IMU_SCALE` at 1.0, and measure again. Finally, set both ports and both scales.

### 4.3 Wheel sizes

Keep the heading near 0 the whole way.

1. Zero it, then push **exactly 96 inches forward**.
2. Zero it again, then push **exactly 96 inches right**.
3. Calculate:

```
new VERTICAL_WHEEL_DIAMETER   = old x 96 / y change shown
new HORIZONTAL_WHEEL_DIAMETER = old x 96 / x change shown
```

### 4.4 Wheel offsets

1. Enter tape measurements first, from the tracking center.
   - `VERTICAL_WHEEL_OFFSET`: **+** if the wheel is right of center
   - `HORIZONTAL_WHEEL_OFFSET`: **+** if the wheel is in front of center
2. Upload, zero it, then turn in place to a heading of **180** using only the right stick.
3. Calculate, using the sign of each change:

```
new VERTICAL_WHEEL_OFFSET   = old - (x change / 2)
new HORIZONTAL_WHEEL_OFFSET = old - (y change / 2)
```

4. Repeat 3 times and average, since the robot can slide a little as it spins.
5. **Find the real center, front to back.** With omni wheels, the robot spins near its center of mass, so a heavy front or back moves the center that way.

```
center shift = taped HORIZONTAL_WHEEL_OFFSET - final HORIZONTAL_WHEEL_OFFSET
```

Positive means the real center is that far **in front of** the axle midpoint. Mark it on the robot and measure the distance sensors from that mark. For example, taped -3.0 and final -3.5 gives +0.5, so the center is half an inch forward.

Do this with the lift down and the robot at competition weight, and repeat it if you move a lot of weight.

### 4.5 Final check

Mark the starting spot with tape. Zero it, drive around for 30 seconds, and return to the exact spot. It should read within about 1 inch of -23.40, -46.80.

**Don't move on until this passes.**

---

## 5. PID tuning

### Before tuning

- Odometry passes the final check above.
- The robot is at competition weight, on field tiles.
- The battery is above 50% and no motors are red.
- The SD card is in the brain.

### Steps

1. **Run Tune Angular first.** It turns in place and needs about 3 x 3 ft.
2. **Let the motors cool,** then run **Tune Lateral**. It drives 48 inches forward and back. Leave a few extra feet in front, because early tries can overshoot.
3. Stay next to **STOP** (or **A**). Stopping early keeps the old gains.
4. When it finishes, it shows the new gains and **Saved to SD card**. They load automatically from then on.

Each tool tries up to 24 sets of gains and keeps the best.

### Check it

Add this above `getRoutines()` in [src/autons.cpp](src/autons.cpp):

```cpp
static void driveTest() {
    chassis.moveToPoint(0, 24, 2000);
    chassis.turnToHeading(90, 1000);
    chassis.moveToPoint(24, 24, 2000);
    chassis.waitUntilDone();
}
```

Then add this to the list inside `getRoutines()`:

```cpp
{"Drive Test", 15000, {0, 0, 0}, false, driveTest},
```

It should end 24 inches forward and 24 inches right of where it started. Compare a tape measure with the dashboard:

- **The dashboard matches the tape, but the robot missed:** PID problem. Tune again.
- **The dashboard doesn't match the tape:** odometry problem. Go back to Part 4.

### Good to know

- **The SD card wins.** If `pid.txt` is on the card, the gains in `config.hpp` are ignored. Delete that file to use `config.hpp` again.
- **No SD card?** Copy the gains from the screen into `LATERAL_GAINS` or `ANGULAR_GAINS`.
- **Retune** after a big change in weight, wheels or gearing.

---

## 6. Distance sensors and MCL

MCL compares the distance sensors with the known field walls and gently corrects x and y. It does **not** correct heading, which comes only from the inertial sensor.

### 6.1 Mounting

This matters more than any setting in the code.

- **One on each side,** facing straight out: front, right, back, left.
- **Level.** A sensor tilted down sees the floor instead of the wall.
- **Rigid.** If it can wobble, its readings will too.
- **Lower than the top of the field wall,** with room to spare.
- **Clear view.** Nothing on the robot may cross the beam, including the lift, the claw and a held game piece, in any position.
- **Avoid game piece height** where you can. A game piece in front of a sensor blocks it.
- **Lenses clean and protected** from hits.

### 6.2 Measuring

For each entry in `DISTANCE_SENSORS`, enter:

| Value | Meaning |
|---|---|
| `port` | Smart port |
| `x` | Inches right of the tracking center (left is negative) |
| `y` | Inches in front of the tracking center (behind is negative) |
| `angleDeg` | Direction it faces: front 0, right 90, back 180, left 270 |

Measure to the **lens**, not the edge of the sensor, and aim for within 1/8 inch. In simulation, a 1 inch mistake on one sensor caused almost 1 inch of position error.

### 6.3 Field size

Measure the inside of your field from wall to wall, both ways, and set `FIELD_INNER_X` and `FIELD_INNER_Y`. Do this for your plywood field, and check again at events. If the size is wrong, every reading is wrong.

### 6.4 Sensor accuracy

Do this for each sensor, reading the `sees` column on the dashboard.

1. Start with `scale` 1.0 and `bias` 0.0.
2. Face the sensor squarely at the wall with the lens **12 inches** away, and write down what it sees.
3. Repeat at **48 inches**.
4. Calculate:

```
scale = 36 / (reading at 48 - reading at 12)
bias  = 12 - (reading at 12 x scale)
```

If both readings are already within about 1/4 inch, leave it alone.

### 6.5 Check MCL

1. Put the tracking center at **x = -23.4, y = -46.8**, facing +y. With the red drivers on your left, that's the tile corner one tile left of center and two tiles toward you.
2. Run **Sensor Test**. **back** and **left** should say `used`, with `sees` close to `expect`. **front** and **right** should say `too far`, which is normal here.
3. Turn in place to heading **180**. Now **front** and **right** should say `used`.
4. Drive around slowly. The `MCL` line should stay within an inch or so of the real position.

If one sensor is always off by the same amount, recheck its `x`, `y` and `bias`. If all of them are off, recheck the field size.

### 6.6 What "MCL says" means

| Message | Meaning |
|---|---|
| `used` | Helping to correct position |
| `too far` | The wall is more than 68 inches away |
| `no reading` | Nothing detected, or the sensor is unplugged |
| `bad angle` | The beam hits the wall more than 30 degrees from straight on |
| `masked wall` | Aimed at a roller, loader or wall cup, so it's ignored |
| `goal in way` | A goal is between the sensor and the wall |
| `blocked?` | The reading doesn't fit, so probably a robot or game piece |

It's normal for one or two sensors to be ignored at any moment. The rollers, loaders and goals are listed in `WALL_MASKS` and `OBSTACLES`. If your sensors sit clear above or below one of them, you can delete its entry.

---

## 7. Writing autons

1. Write a function in [src/autons.cpp](src/autons.cpp), above `getRoutines()`.
2. Add a line to the list. It appears on the menu automatically.

```cpp
// name, time limit, start pose {x, y, heading}, MCL, function
{"Left", ALLIANCE, {-60, 35, 90}, true, leftSide},
```

Keep names to 14 letters. Use `ALLIANCE` for the 20 second auton and `SOLO` for the 75 second solo coding match (manual v4.0).

**The Left and Right paths are only short examples,** and Solo Coding is empty. Replace them with your own.

### Rules

- **Measure the real start position** and put the robot in the same place every time, within an inch. MCL fixes small mistakes, not big ones.
- **Moves return right away.** Call `chassis.waitUntilDone();` before using a mechanism.
- **Never write `while (true)`.** The program has to be able to end.
- **Don't call `chassis.setPose()`** in the middle of a path.
- **Use the red coordinates on blue too.** The field is the same when turned 180 degrees.

### Helping MCL

- MCL pauses while the robot turns faster than 60 degrees per second. It catches up when driving straight or stopped.
- It works best facing squarely at a wall (0, 90, 180 or 270) with one wall within 68 inches on each axis.
- Before a precise score, stop squarely for about 0.3 seconds so it can finish correcting.

### Showing your own text

Add `#include "match/dashboard.hpp"` at the top, then:

```cpp
match::dashboard.setMessage(0, "at goal");
```

There are two lines, 0 and 1.

---

## 8. Lift and claw

These are off until you set `MECHANISMS_ENABLED = true`. **This code has only been compiled, not tested on a lift,** so go slowly and keep hands clear.

1. Fill in the `lift` and `claw` ports.
2. Set `BOTTOM_ANGLE`, `MIN_ANGLE`, `MAX_ANGLE` and `PRESETS`. Angles are the arm's degrees from horizontal, and up is positive.
3. Set `SENSOR_TO_ARM`: how many degrees the arm moves for each degree the rotation sensor turns.
4. **Before turning it on, check directions in Devices.** Raise the lift by hand. All four motors and the rotation sensor must count **up**. Flip the port sign of any that count down.
5. Set `MAX_POWER` to about 40 for the first tests.
6. Always start the program with the lift **all the way down**. That's how it knows its angle.
7. Tune in this order:
   - `GRAVITY`: raise it until the lift holds level without sagging.
   - `kP`: raise it until the lift reaches its presets quickly.
   - `kD`: raise it until the lift stops bouncing.
8. Put `MAX_POWER` back to 127.

**Buttons:** L1 is up one preset, L2 is down one, and R1 is the claw. If the claw works backward, flip `CLOSED_WHEN_EXTENDED`.

---

## 9. Competition day

- [ ] Field size checked (`FIELD_INNER_X`, `FIELD_INNER_Y`)
- [ ] SD card in the brain
- [ ] Battery charged, motors green
- [ ] Distance sensor lenses clean and not bumped
- [ ] Robot placed at its start position, then the program started and left still for 3 seconds
- [ ] Correct **blue** program selected. It always starts on the first one, so check every match.
- [ ] Start with **A** on the controller, not the screen, so there's no countdown
- [ ] Press **X** when driver control begins

---

## 10. Troubleshooting

| Problem | Check |
|---|---|
| Heading drifts while sitting still | The robot moved during calibration. Restart the program. |
| Robot curves when driving straight | Motor signs, a hot or unplugged motor, friction on one side |
| Position changes when turning in place | Wheel offsets (4.4) |
| Distances are off by a steady percentage | Wheel sizes (4.3) |
| Turns are off by a little more each time | `IMU_SCALE` (4.2) |
| x or y stops changing | A tracking wheel isn't touching the floor, or its sensor is unplugged |
| Changing PID in `config.hpp` does nothing | Delete `pid.txt` from the SD card |
| Robot shakes or overshoots at the end of moves | Tune again with cool motors and a charged battery |
| Position is good at first, then jumps with MCL on | Sensor offsets, field size, or a sensor seeing part of the robot |
| MCL line never corrects | Look at `MCL says` for each sensor (6.6) |
| "Restart the program to get back to the menu" | An auton was stuck when you went to driver control. Restart the program. |
| Lift won't move | `MECHANISMS_ENABLED`, the rotation sensor's cable, port signs |

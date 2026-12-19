# Vortex 23481's robot

Vortex 23481's robot is the third built-in robot ([fixed-robots](fixed-robots.md)). It plays BIOBUZZ: the field **BIOBUZZ presented by RTX (2026-27), Vortex 23481 robot** (id `vortex`) is BIOBUZZ's field ([biobuzz](../fields/biobuzz.md)) with this robot on it, because `RobotProfiles.forField("vortex")` is `RobotProfiles.vortex()`. The team's project runs unmodified on it (`VortexTests`, below). This page says where the robot's numbers come from, which are estimates, how the team's project is run, what the simulation found in it, and how the window's picture is made.

## Where the numbers come from

| Source | What it gives |
|---|---|
| The team's project (TeamCode: Pedro Pathing 3.0.1 with its Foresight tuner, SolversLib 0.3.5, a goBILDA Pinpoint and a Limelight) | Every hardware name, the drive motors' directions (`Constants`: `FL` and `BL` forward, `FR` and `BR` reversed), the servo positions of the turret, hood, stopper and flower arms, the servos' 320 degrees of travel (`Turret.SERVO_RANGE`), the shot speeds, and the four drivetrain numbers Foresight measured on the robot |
| The Onshape CAD (document "so 3", tab "Assembly General") | The frame (393 by 293 mm), the 104 mm mecanum wheels 185.5 mm apart front to back and 241 mm side to side, the 9:108 drive gears (12:1), the turret's axis (the 80-tooth ring, 23.65 mm behind the centre of the wheels) and its gears (40:24 to the pinion, 40:80 to the ring: 1.2 servo turns to one of the turret), the 72 mm flywheel on a 2:1 belt, the path of the pieces (under the front roller, up the ramp of compliant wheels, up the column on the turret's axis), the laser's place, and the flower arms' hinge with their 250 mm ramp |

The robot frame is X forward, Y left, Z up, with the origin at the centre of the four wheels 0.160 m above the floor (the middle of the 300 mm chassis box, which stands 10 mm off the floor). From the current CAD, `x = -(y_cad - 23.75 mm)`, `y = x_cad + 1.55 mm`, `z = z_cad - 35.7 mm`.

## The hardware

The code finds every device by name, and the ports are not in the code, so **the ports are chosen**.

| Name in the code | Hub and port | In the simulator |
|---|---|---|
| `FL`, `BL`, `FR`, `BR` | Control Hub motors 0, 1, 2, 3 | The four wheels; `FR` and `BR` mirrored (Pedro's `REVERSE`); the bare 6000 rpm goBILDA winding behind 12:1 |
| `Intake` | Expansion Hub motor 0 | The front roller, 3.7:1 (1620 rpm); the code sets it `FORWARD` and takes pieces in with positive power |
| `indexer` | Expansion Hub motor 1 | The rollers up the ramp and the column, 3.7:1; the code sets it `REVERSE` |
| `S1`, `S2` | Expansion Hub motors 2, 3 | The flywheel; the code shoots with negative velocity |
| `turret`, `turret2` | Control Hub servos 0, 1 | The turret: forward at position 0.5; a full stroke of the servos (300 degrees, fitted) turns it 250 degrees through the CAD's 1.2 gearing |
| `hood` | Control Hub servo 2 | The hood: launch 50 degrees up at position 0 to 60 at 1 (the code keeps it at 1) |
| `Stopper` | Control Hub servo 3 | The gate across the column at the fourth point of the path; it lets pieces by above 0.725 of its travel, halfway between the code's idle (0.65) and shoot (0.80) positions |
| `flowerL`, `flowerR` (mirrored) | Control Hub servos 4, 5 | The flower arms and their ramp: `Flower.POSITION_IN` (0.2) tilts them 35 degrees down, the ramp's front edge just off the floor, 14.6 in ahead of the robot's centre (fitted, below); `POSITION_OUT` (0.85) folds them up and back 154 degrees |
| `led` | Expansion Hub servo 0 | The indicator light; it accepts commands and does nothing |
| `laser` | Control Hub digital 0 | The infrared proximity switch (3124-0001-0001) on the left of the ramp, looking across it, 0.12 m reach; it reads low while a piece is in front, which is where the fourth piece of a full load waits, so the code knows the robot is full |
| the Pinpoint | found by its driver class | Ideal ([page](../devices/pinpoint.md)); the code's pod offsets (-1.396 and -6.900 in) and directions are accepted and ignored |
| the Limelight | found by its driver class | On the chassis at (0.17, 0, 0.06) m looking forward 20 degrees up ([page](../devices/limelight.md)) |

## The drivetrain fit

The wheel damping, the wheel friction, the rollers' drag and their rolling resistance are fitted to the four numbers Pedro's Foresight tuner measured on the robot (`Constants`); the rest of the chassis is BIOBUZZ's ([fixed-robots](fixed-robots.md)). `DrivetrainCalibrationTest` measures them as Foresight does: it times the coasting deceleration down to 1 in/s, where Pedro 1.x, which Hornet and BIOBUZZ were fitted with, goes down to 0.1 in/s.

| Number | Foresight on the robot | Simulator |
|---|---|---|
| Forward speed at full power | 78.83 in/s | 78.79 in/s |
| Sideways speed at full power | 62.48 in/s | 62.53 in/s |
| Forward coasting deceleration | -25.52 in/s^2 | -25.47 in/s^2 |
| Sideways coasting deceleration | -65.26 in/s^2 | -65.33 in/s^2 |

Fitted: wheel damping 0.0100 N m s/rad, roller drag 1.29 N s/m, wheel friction 0.058 N m, roller rolling resistance 0.059. The traction friction is 1.30 and the mass 12.5 kg.

## The shooter

The CAD's flywheel (a 72 mm wheel on a 2:1 belt) would give a piece 2.6 m/s at the team's 640 ticks/s, which does not reach the HIVE. The team's KV (full power at about 1190 ticks/s) also says the motor turns faster per count than its 28 counts per turn. So the shooter is fitted to the team's code and shots instead:

- **Drag, from the team's KV.** Each shooter motor carries the viscous drag that leaves its curve nothing at full power and 1192 ticks/s (`VORTEX_FLYWHEEL_DRAG_NMS_PER_RAD`), so 640 ticks/s takes the 54% power `ShooterControl.KV` gives, as on the robot. The drag first used, copied from another robot's shooter, let the flywheel run almost free: the team's controller held it 18 ticks/s over its target and overshot after every shot, and driving swung it from about 600 to 770 ticks/s, so the later shots of `AutoMain`, which feed at once after a path, left at whatever speed it had and fell short.
- **Inertia, from the shots.** 5.0e-4 kg m^2 per motor (`VORTEX_FLYWHEEL_INERTIA_KGM2`): a piece then takes about 3% of the flywheel's speed, and the four the robot fires within a tenth of a second leave at nearly one speed. A tenth of that, about what the CAD's wheel would be, lost 13% a piece.
- **Launch speed, from the shots.** A piece leaves at 0.70 of the surface speed of a 0.0567 m radius, 5.7 m/s at 640 ticks/s (the team's shot table implies 5.5), from the top of the hood at (-0.020, 0, 0.148) m with the turret forward. Every radius from 0.0556 to 0.0578 m puts `AutoMain`'s four preloads into the HIVE and some of its second and third shots into the other CELL once the HIVE has tipped; 0.0567 m is the middle.

**The CAD or the encoder is not what the robot has.** Measure a shot's speed on the robot to replace the fit.

## The team's Pedro field

The team's code works on a Pedro field 141.5 in across (`RobotConstants.FIELD_SIZE`), and the simulator's is 141.17 in, the official CAD's. `VortexTests.fieldPose` places a Pedro pose on the field:

- field X = (70.75 - Pedro y) x 0.0254 m;
- field Y = (Pedro x - 70.75) x 0.0254 m;
- heading = Pedro heading + 90 degrees.

Pedro +y is the field's -X (away from the audience) and Pedro +x its +Y (towards the blue wall). The code's red goal for the near side, `RED_GOAL_RIGHT` (58.4, 57.5), then lands within an inch of the red HIVE's CELL that faces up. A pose against a wall lands 0.17 in nearer to it.

## Running the team's project

```powershell
.\gradlew.bat :acceptance-tests:test --tests "dev.ftcsim.acceptance.VortexTests" "-Pftcsim.vortex=<checkout>" "-Pftcsim.vortexPackage=<folder>" "-Pftcsim.jdk=<JDK 17>"
```

The first run imports the checkout into the folder, with the JDK 17 and the Android SDK the import needs (`ANDROID_HOME`, or `-Pftcsim.androidSdk=<folder>`; [prepared program](../architecture/prepared-program.md)). Later runs need only `-Pftcsim.vortexPackage` and `-Pftcsim.jdk`, and run the import the folder already holds: to run a changed checkout, import it into a new folder. Every test prints `VORTEX>` lines: the robot's pose, its turret, what it holds, its sensors and the score.

| Test | What it checks |
|---|---|
| `everyOpModeInitialisesStartsAndStopsCleanlyWithNothingUnmapped` | All 13 OpModes reach IDLE with nothing unmapped and no problems. The blue and red files warn "ended prematurely", as a LinearOpMode without `waitForStart` does |
| `theMainAutoShootsItsPreloadsAtTheHiveAndCollectsFromTheCorner` | `AutoRed` (`MainAutoRed`) from its first shooting spot, after 2 s in INIT: the preloads stay aboard until its 1.7 s wait after START ends, its first shot then puts at least three of them into the red CELL, its path through the red corner picks up the GARDEN's four POLLEN, its later shots put at least three into the other CELL once the HIVE has tipped, and it scores LEAVE. It reports, without checking, how many of the second shot go in and how many POLLEN the second FLOWER gives (see below) |
| `theTeleOpsControlsDriveTheRobotAndMoveEachMechanism` | `Drive` from its default red pose: the laser sees the fourth preload; the right bumper lowers the flower arms to -35 degrees and releasing it folds them; the right trigger shoots all four, which go into the red CELL that faces up and tip the HIVE; and the left stick drives the robot towards the red wall field-centrically without turning it |

## What the simulation found in the team's code

**The autonomous waits counted from INIT (fixed).** `AutoMain`, `AlianceAuto` and `AutoMainVision` (since split into `AutoMainRed`, `AutoMainBlue`, `AutoMainVisionRed` and `AutoMainVisionBlue`, all four with the fix; `AlianceAuto` was removed) called `schedule(auto)` in `initialize()`. SolversLib 0.3.5's `CommandScheduler.schedule` initialises the command at once, a `SequentialCommandGroup` initialises its first command, and `WaitCommand.initialize()` starts its timer. So the first wait (1.6 s in `AutoMain` and `AutoMainVision`, 2.5 s in `AlianceAuto`) ran out during INIT. After a normal INIT the preloads left the moment START was pressed, before the turret had aimed (`bot.run()`, which aims it, only runs after START), and `AlianceAuto`'s wait for its partner's TIP was gone. The three OpModes now schedule the command in `preRun()`, which `CommandOpMode` calls once after START, and the autonomous tests check that the waits count from START, so they need a checkout with that change. Each autonomous now ends 1.6 s (`AutoMain`, `AutoMainVision`) or 2.5 s (`AlianceAuto`) later than it did on the robot after a normal INIT. In the simulator that still fits: `AutoMain` is parked 24 s into AUTO and `AlianceAuto` 12.5 s in.

**The turret's two constants make up for each other.** `Turret.setAngle` turns an angle into a servo position as if the servos turned the turret one for one over 320 degrees (`0.5 + angle / SERVO_RANGE`), but the CAD's gears turn the turret only 1 / 1.2 of the servo, and the servos travel about 300 degrees (fitted, below), so the turret turns 250 degrees over the stroke, 1 / 1.28 of the angle the code asks for. And `Turret.getTurretPose` puts the turret `CENTER_OFFSET_INCHES` (15.3 in) ahead of the robot, where the CAD has it 0.93 in behind the centre. Each alone would miss: with 320 degrees of turret the preloads from `AutoMain`'s first spot (heading 180) went 17.7 degrees beside the CELL. Together they aim within 6 degrees of the HIVE from every spot the team shoots from (`AutoMain`'s four and the TeleOp's start), which is why the robot scores there; the simulator models the gears, so they go in here too. Fixing one without the other breaks the aim. Fixing both (`SERVO_RANGE = 300 / 1.2`, with the servos' real travel in place of 300, and `CENTER_OFFSET_INCHES = -0.93`) would aim at the CELL from anywhere, not only from the spots the offset was tuned at, but changes every shot on the robot: try it in the simulator and then on the robot.

**The intake takes pieces across the roller's whole width.** The GARDEN's four POLLEN lie along the audience wall, 4.4 in to the side of the line `grabcorner1` drives. The front roller's wheels span 278 mm in the CAD, 2 in vectored wheels out to 139 mm either side of the middle that draw a piece in to the column, so the simulator takes a piece whose centre is within 139 mm of the middle. It took 100 mm at first, and the corner gave two or three of the four.

**The FLOWER pickups needed a real-sized field.** The flower arms carry no rollers: lowered, their ramp is a chute from the floor up to the front roller, and a ball comes off a FLOWER only when the robot drives in far enough that the stack, held by the FLOWER's pipes, climbs the ramp to the roller, with the FLOWER's axis about 10.3 in ahead of the robot's centre. The simulated field was 144 in across, with every FLOWER 1.48 in further out than on a real field, so the team's paths stopped short: the ramp lifted the stack, no ball reached the roller, and folding the arms threw the stack off. The field is now the official CAD's 141.17 in ([biobuzz](../fields/biobuzz.md)): `AlianceAuto` takes four POLLEN from its FLOWER, and `AutoMain` three pieces in the corner and four from its first FLOWER. `AutoMain`'s second FLOWER gives one piece at most, and not for lack of reach. `grabflower3` is a straight line from `shoot3`, so the robot comes in sideways along the red wall at about 1.1 m/s, still finishing its turn, with the arms already down (`FlowerCommand` lowers them when the group starts). The lowered ramp, 11 to 13 in ahead of the robot's centre, clips the bottom POLLEN of the stack from the side and knocks it out; backing out to `pregrabflower2` then drags two more off the FLOWER, and `grabflower4` takes one of them. The first FLOWER's curved path arrives head on. Starting 1 to 2.5 in nearer the red wall, to make up the 1.8 in that `grabflower3` stops further out than `grabflower1`, does not cure it and loses the later shots. **The team's commit 84e92ea changed what these fits stood on.** It reversed the code's intake (now `FORWARD`) and indexer (now `REVERSE`) motors, which the profile follows; flipped the Pinpoint's X pod offset (+1.396 to -1.396 in) and direction, which the ideal Pinpoint ignores; retuned Pedro's Foresight constants (84.24 in/s forward, 65.97 in/s strafe); and moved the FLOWER grabs: `grabflower1` now stops 13.4 in from FLOWER 1 (10.3 before), `grabflower3`/`grabflower4` 11.1 in from FLOWER 2 (12.0 before). A wrong pod offset puts the real robot elsewhere than its odometry says after it turns, which is the likeliest reason the robot took stacks the simulator said it could not reach, so the turret travel and the ramp reach below were probably fitted to that error. On the new code `AutoRed` puts 3 of the second shot in, takes 1 POLLEN from FLOWER 1 and 2 from FLOWER 2. The drivetrain fit (above) is still to the old Foresight numbers.

**The ramp's reach is fitted to the second FLOWER.** The team's robot takes all four POLLEN there, but `grabflower3` and `grabflower4` stop with the FLOWER 12.0 in ahead of the robot's centre, and with the CAD's reach (the ramp's front edge 13.1 in ahead) no ball climbs from there to the roller; from `grabflower1`'s 10.3 in all four do. The simulator's ramp therefore sits 30 mm further out on its arms, its front edge 14.6 in ahead, with the arms lowered 35 degrees instead of 41 so the edge stays just off the floor. Scanned: 0 and 15 mm take one piece at the second FLOWER, 25 to 35 mm take three and keep all four at the first FLOWER and in `AlianceAuto`, 45 mm drops one at the first. The fourth POLLEN is still lost: `grabflower3` comes in sideways along the red wall at about 1.1 m/s, and the ramp's side meets the bottom POLLEN and sends it half a metre along the wall. Arms lowered 41 to 49 degrees, the ramp riding up over the FLOWER's rim, and keeping the ramp off the pieces while the robot slides (which leaves the stack whole) were tried; the last shows the knock is the only loss. A real ramp is carried on two tall side plates (the CAD's "brazo flower"), which would meet the FLOWER's rings before the ramp meets the ball; the simulator's ramp is a kinematic body that passes through fixed field parts, so it cannot show that. Where the real robot stands at the end of `grabflower4`, and a video of that grab, would show whether the fit stands for the right thing.

## What is estimated

- The mass (12.5 kg; the CAD has none) and the ports.
- The servos: every one is the catalogue's positional `axon-mini-plus`, since the CAD's SWYFT SR-Servo-01 has no published travel.
- The turret's ratio: the CAD's 1.2 gearing on servos that travel 300 degrees, a full stroke turning the turret 250 degrees. The CAD's SWYFT SR-Servo-01 has no published travel, so it is fitted to the shots the robot scores with the code's aim: every travel from 290 to 315 degrees puts all four pieces of `AutoMain`'s first, second and third shots into the HIVE, 320 drops one from each of the second and third (the second shot goes in from 30 degrees off the CELL's axis, so it has the least room), and 280 misses with the first. 300 is near the middle and is the catalogue servo's own travel.
- The hood's range (50 to 60 degrees of launch) and the stopper's release (0.725 of its travel).
- The flower arms: 1:1 gears to 300-degree servos, so 0.2 is -35 degrees and 0.85 is 160 degrees; the ramp's thickness. The ramp's reach is fitted (below), and the angle keeps its front edge as far off the floor as the CAD's arm at 41 degrees.
- The shooter's drag, inertia and launch speed (above), the Limelight's mount (only its bracket is in the CAD) and the laser's reach (0.12 m).

## The picture

`tools/cad/convert_vortex.py` makes the window's picture, `desktop-ui/src/main/resources/dev/ftcsim/ui/model/vortex.model` (about 21,500 triangles), from the glTF export the team committed for AdvantageScope on 6 December 2026: `advantagescope/Robot_Vortex23481/model.glb`, in commit `b8734c1` of their repository and removed again in `3807257`. It needs only numpy:

```powershell
cmd /c "git -C <checkout> show b8734c1:advantagescope/Robot_Vortex23481/model.glb > model.glb"
```

```powershell
python -I tools\cad\convert_vortex.py model.glb desktop-ui\src\main\resources\dev\ftcsim\ui\model\vortex.model 30000
```

Then `:desktop-ui:test --tests "*RobotModelRenderTest*"` writes `desktop-ui\build\screens\vortex-cad-*.png`.

The converter leaves out fasteners, bearings and parts under 12 mm. It draws round parts as cylinders or rings, small and blocky parts as boxes, and everything else as its own mesh merged on a grid of a few millimetres. The wheels are drawn from scratch as 104 mm mecanum wheels. Its `--list` prints every part with its group and its centre, which is how to measure the axes again in a newer export (the constants at the top of the script). The December export is older than the CAD the profile was measured on: its turret stands 12.85 mm further forward and its arm hinge 7.4 mm lower. The converter moves both onto the profile's axes, so the picture turns where the robot does, but the shooter drawn is December's.

| Group | Turns with |
|---|---|
| The four wheels and their 108-tooth gears | The wheels |
| The turret, with the shooter on it | The turret's yaw, about x -0.02365 m |
| The flywheel (the 72 mm wheel, its hubs and pulleys) | `S1`, over 2:1 |
| The intake roller (its compliant and vectored wheels) | `Intake`, over 3.7 |
| The indexer's three rollers | `indexer`, over 3.7 |
| The flower arms and the ramp | The flower servos: the arm's angle above level |

The export names no part for the hood or the stopper, so they are drawn fixed, and the belts stay on the chassis.

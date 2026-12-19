package dev.ftcsim.simulator.robot;

import dev.ftcsim.contracts.hardware.HardwareDirectory;
import dev.ftcsim.contracts.snapshot.RobotJoint;
import dev.ftcsim.contracts.world.Vec3;
import dev.ftcsim.hardware.device.rev.ThroughBoreEncoder;
import dev.ftcsim.mechanisms.CaptureSpec;
import dev.ftcsim.mechanisms.Condition;
import dev.ftcsim.mechanisms.LaunchSpec;
import dev.ftcsim.mechanisms.StorageSpec;
import dev.ftcsim.mechanisms.Volume;
import dev.ftcsim.physics.DcMotor;
import dev.ftcsim.physics.MecanumConfig;
import dev.ftcsim.physics.WheelPosition;
import dev.ftcsim.simulator.robot.RobotSpec.CameraMount;
import dev.ftcsim.simulator.robot.RobotSpec.ColorSensor;
import dev.ftcsim.simulator.robot.RobotSpec.ImuMount;
import dev.ftcsim.simulator.robot.RobotSpec.Joints;
import dev.ftcsim.simulator.robot.RobotSpec.Limelight;
import dev.ftcsim.simulator.robot.RobotSpec.Motor;
import dev.ftcsim.simulator.robot.RobotSpec.Servo;
import dev.ftcsim.simulator.robot.RobotSpec.ServoJoint;
import dev.ftcsim.simulator.robot.RobotSpec.Shaft;
import dev.ftcsim.simulator.robot.RobotSpec.Turret;
import dev.ftcsim.simulator.robot.RobotSpec.TurretEncoder;
import dev.ftcsim.simulator.robot.RobotSpec.Wheel;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The built-in robots of the simulator: Hornet (on DECODE and the bare floor), BIOBUZZ, and Vortex 23481's robot (on
 * BIOBUZZ's field when the field is chosen as Vortex's). Refitting one means editing the numbers here.
 *
 * <p>Hornet's are the numbers it was fitted on ({@code docs/robots/hornet-fit.md}). BIOBUZZ's come from the team's
 * actuator table, CAD and calibrated team code; the colour sensors' mounts are estimates from the ball path, not
 * measured. Vortex's come from its Onshape CAD and its team code ({@code docs/robots/vortex.md}), with the shooter fitted
 * to the team's shot table.
 */
public final class RobotProfiles {

    private static final int CONTROL_HUB = 173;
    private static final int EXPANSION_HUB = 2;
    private static final String YELLOW_JACKET = MotorCatalog.GOBILDA_BARE;

    private static final String STORAGE = "magazine";
    private static final String INTAKE = "front";
    private static final String LAUNCHER = "shooter";

    /**
     * BIOBUZZ's calibrated Limelight pose: 5.434666889764 inches ahead of the turret's 3.522 inch pivot,
     * 16.96944346457 inches above the floor, pitched 41 degrees up. The profile uses the chassis box centre, 0.1824 m
     * above the floor, as its origin.
     */
    public static final CameraMount BIOBUZZ_CAMERA = new CameraMount(
            (3.522 + 5.434666889764) * 0.0254, 0.0, 16.96944346457 * 0.0254 - 0.1824, 0.0, 41.0, 0.0);

    /** Servo turns to one turn of a colibri arm (the CAD's 40:30 gears). */
    public static final double COLIBRI_RATIO = 40.0 / 30.0;

    /**
     * The colibri arm's angle when its 300-degree servo is at 0 rad (position 1.0 on the mirrored left servo):
     * calibrated so the team's open position (0.49) puts the arms down at 0 degrees (FLOWER height) and closed (0.05)
     * stows them up at 99 degrees.
     */
    public static final double COLIBRI_REST_RADIANS = -Math.toRadians((1.0 - 0.49) * 300.0 / COLIBRI_RATIO);

    /** Servo turns to one turn of the hood (the CAD's 28:14 spur stage and 365:72 hood arc: 365:36 = 10.1389). */
    public static final double HOOD_RATIO = 365.0 / 36.0;

    /** Servo turns to one turn of the stopper. */
    public static final double STOPPER_RATIO = 1.0;

    /** The hood's angle above level with its servo's shaft at 0: the lower limit of its range in the CAD. */
    public static final double HOOD_REST_RADIANS = Math.toRadians(1.0);

    /** How high a piece leaves with the servo's shaft at 0, the hood at its 1 degree: 51 degrees, and the hood's angle adds to it. */
    public static final double HOOD_BASE_ELEVATION_RADIANS = Math.toRadians(51.0);

    /**
     * How far the hood turns from its rest to its stop: 27 degrees, which sends a piece up at 51 to 78 degrees, fitted
     * to the team's competition shot table ({@code LaunchConstants}, 24.3 to 64.1 in). The servo (a Super Speed, 300
     * degrees) reaches it at position 0.9125.
     */
    public static final double HOOD_RANGE_RADIANS = Math.toRadians(27.0);

    /** Estimated release point halfway between the calibrated stopper commands: 150 degrees shut, 300 open. */
    public static final double STOPPER_OPEN_RADIANS = Math.toRadians(225.0);

    /** The radius of BIOBUZZ's flywheels: 3 in Stealth wheels. */
    public static final double BIOBUZZ_FLYWHEEL_RADIUS_M = 0.0381;

    /** The shooter wheels' axle in the CAD (robot frame, metres), under the hood's pivot. */
    public static final Vec3 BIOBUZZ_WHEEL_AXLE = new Vec3(0.162, 0.0, 0.2146);

    /** How far from the axle a POLLEN's centre is as it rides round the wheels' rim: the wheel's radius and the piece's (1.40 in). */
    public static final double BIOBUZZ_EXIT_RADIUS_M = BIOBUZZ_FLYWHEEL_RADIUS_M + 0.0356;

    /** BIOBUZZ's robot holds four POLLEN, its preloads (the manual allows four), in a column long enough for them to queue. */
    public static final int BIOBUZZ_CAPACITY = 4;

    private static final int DECODE_CAPACITY = 3;
    private static final double BIOBUZZ_COLUMN_X = 0.089;
    private static final int BIOBUZZ_TURNED_FROM_POINT = 5;
    private static final int BIOBUZZ_GATE_POINT = 4;

    /** DECODE's path: in at the front, up and back to a fixed launcher over the rear. */
    private static final List<Vec3> DECODE_PATH = List.of(
            new Vec3(0.27, 0.0, -0.10), new Vec3(0.05, 0.0, 0.0), new Vec3(-0.12, 0.0, 0.26));

    /** Where a BIOBUZZ piece waits for the shot: pinched between the feeder roller and the wheels. From the CAD. */
    private static final Vec3 BIOBUZZ_WAIT = new Vec3(0.092, 0.0, 0.233);

    /**
     * BIOBUZZ's path in the CAD, for the centre of a POLLEN (robot frame, metres): in at the intake roller, up the
     * curve of compliant wheels, up the column under the turret and through the turret to {@link #BIOBUZZ_WAIT}. The
     * last two points are inside the turret and turn with it.
     */
    private static final List<Vec3> BIOBUZZ_PATH = List.of(
            new Vec3(0.27, 0.0, -0.14), new Vec3(0.15, 0.0, -0.10), new Vec3(0.115, 0.0, -0.05), new Vec3(0.098, 0.0, 0.0),
            new Vec3(BIOBUZZ_COLUMN_X, 0.0, 0.06), new Vec3(BIOBUZZ_COLUMN_X, 0.0, 0.215), BIOBUZZ_WAIT);

    private static final LaunchSpec.Exit BIOBUZZ_EXIT = new LaunchSpec.Exit(BIOBUZZ_WHEEL_AXLE, BIOBUZZ_EXIT_RADIUS_M);
    private static final double BIOBUZZ_FIXED_ELEVATION_RADIANS = Math.atan2(0.8192, 0.5736);

    // --- Vortex 23481 -----------------------------------------------------------------------------------------------
    // Robot frame: the centre of the four wheels, 0.160 m above the floor (the chassis box below). From the Onshape CAD
    // ("so 3", Assembly General): x = -(y_cad - 23.75 mm), y = x_cad + 1.55 mm, z = z_cad - 35.7 mm.

    /** Vortex's turret axis: 23.65 mm behind the centre of its wheels, on its centreline (the CAD's 80-tooth ring). */
    public static final double VORTEX_TURRET_AXIS_X = -0.02365;

    /**
     * Servo turns to one turn of Vortex's turret: the CAD's gears (40:24 to the pinion, 40:80 to the ring) on the
     * catalogue's 300-degree servo, so a full stroke turns the turret 250 degrees. The CAD's SWYFT SR-Servo-01 has no
     * published travel, so it is fitted to the shots: the team code takes 320 servo degrees for 320 turret degrees
     * ({@code Turret.SERVO_RANGE}), and with its 15.3-inch turret offset the robot scores all three of {@code AutoMain}'s
     * shots that reach the HIVE. A travel of 290 to 315 degrees does that in the simulator; 320 drops a piece from each of
     * the second and third shots, 280 misses with the first (docs/robots/vortex.md).
     */
    public static final double VORTEX_TURRET_RATIO = 1.2;

    /** The turret faces forward with its servos at position 0.5, 150 degrees of their 300, as the team code sends. */
    public static final double VORTEX_TURRET_ZERO_RADIANS = Math.toRadians(150.0);

    /** The radius of Vortex's flywheel: the goBILDA 72 mm wheel of the CAD (3626-0014-0072). */
    public static final double VORTEX_FLYWHEEL_RADIUS_M = 0.036;

    /** Motor turns to one turn of the flywheel in the CAD: 30-tooth pulleys on the motors, 60-tooth on the flywheel. */
    public static final double VORTEX_FLYWHEEL_RATIO = 2.0;

    /**
     * The launch's surface speed per radian of a shooter motor, fitted: with {@link #VORTEX_LAUNCH_EFFICIENCY} a piece
     * leaves at 5.7 m/s at the team's steady 640 ticks/s, which puts the main autonomous's four preloads into the HIVE
     * from its first spot and most of its later shots into the other CELL once the HIVE has tipped (0.0556 to 0.0578 m
     * all do; the team's shot table implies 5.5 m/s). The CAD's 2:1 belt to a 72 mm wheel would give 0.018 m and 2.6 m/s,
     * too slow to reach the HIVE, and the team's KV (full power at about 1190 ticks/s) also says the motor turns faster
     * per count than 28 counts per turn: the CAD or the encoder is not what the robot has.
     */
    public static final double VORTEX_LAUNCH_RADIUS_M = 0.0567;

    /** The share of the surface speed a piece leaves with, as BIOBUZZ's. */
    public static final double VORTEX_LAUNCH_EFFICIENCY = 0.70;

    /**
     * The drag on each shooter motor, fitted to the team's feedforward: {@code ShooterControl.KV = 0.000839} power per
     * tick a second puts full power at 1192 ticks/s, so the drag is the torque the motor's curve has left at that speed.
     * Holding the team's 640 ticks/s then takes the 54% power the feedforward gives, as on the robot; with a free-running
     * flywheel the team's controller held 18 ticks/s over its target and overshot after every shot.
     */
    public static final double VORTEX_FLYWHEEL_DRAG_NMS_PER_RAD = flywheelDrag(1.0 / 0.000839);

    /**
     * What each shooter motor turns, its share of the flywheel seen at the motor, fitted: a piece then takes about 3% of
     * the flywheel's speed, so the four the robot fires within a tenth of a second leave at nearly one speed, as a
     * robot that scores all four must. A tenth of this, about what the CAD's 72 mm wheel would be, lost 13% a piece.
     */
    public static final double VORTEX_FLYWHEEL_INERTIA_KGM2 = 5.0e-4;

    /** Servo turns to one turn of Vortex's hood, estimated: 300 degrees of servo for 10 degrees of hood. */
    public static final double VORTEX_HOOD_RATIO = 30.0;

    /** How high a piece leaves with the hood servo at position 0, estimated with the hood's range from the team's shot table. */
    public static final double VORTEX_HOOD_BASE_ELEVATION_RADIANS = Math.toRadians(50.0);

    /** How far the hood tilts the launch, servo position 0 to 1: 50 to 60 degrees; the team code keeps it at 1 ({@code Hood.POSITION_SHORT}). */
    public static final double VORTEX_HOOD_RANGE_RADIANS = Math.toRadians(10.0);

    /** Where a piece leaves Vortex's robot with the turret facing forward: off the front of the flywheel, at the top of the hood. */
    public static final Vec3 VORTEX_MUZZLE = new Vec3(-0.020, 0.0, 0.148);

    /** The stopper lets pieces by from halfway between the team's idle (0.65) and shoot (0.80) positions of its 300-degree servo. */
    public static final double VORTEX_STOPPER_OPEN_RADIANS = Math.toRadians(0.725 * 300.0);

    /**
     * The flower arms' angle above level with their servos at position 0. The team code's {@code Flower.POSITION_IN} (0.2),
     * which its FLOWER command uses, tilts them 35 degrees down so the ramp's front edge is just off the floor in front;
     * {@code POSITION_OUT} (0.85), at init and the rest of the time, folds them up and back 160 degrees, inside the robot's
     * 18 inches. With 1:1 gears to 300-degree servos; positive raises the ramp. The angle goes with the ramp's fitted reach
     * ({@link #VORTEX_FLOWER_RAMP}): it keeps the front edge where the CAD's 41 degrees put it above the floor.
     */
    public static final double VORTEX_FLOWER_REST_RADIANS = Math.toRadians(-35.0 - 0.2 * 300.0);

    /** Vortex's robot holds four POLLEN, the fourth in front of its laser, which is how the team code knows it is full. */
    public static final int VORTEX_CAPACITY = 4;

    private static final int VORTEX_GATE_POINT = 4;

    /**
     * Vortex's path for the centre of a POLLEN: under the front roller, up the ramp of compliant wheels to under the
     * turret, and up the column on the turret's axis between the indexer's rollers to the stopper (point 4) and the
     * flywheel. Spaced so the fourth piece of a full load waits in front of the laser.
     */
    private static final List<Vec3> VORTEX_PATH = List.of(
            new Vec3(0.200, 0.0, -0.124), new Vec3(0.139, 0.0, -0.103), new Vec3(0.002, 0.0, -0.040),
            new Vec3(VORTEX_TURRET_AXIS_X, 0.0, -0.020), new Vec3(VORTEX_TURRET_AXIS_X, 0.0, 0.016),
            new Vec3(VORTEX_TURRET_AXIS_X, 0.0, 0.100));

    /** The laser (an infrared proximity switch, 3124-0001-0001 in the CAD) on the left of the ramp, looking across it; it pulls its line low on a piece. */
    public static final RobotSpec.DigitalSensor VORTEX_LASER =
            new RobotSpec.DigitalSensor("laser", CONTROL_HUB, 0, 0.1345, 0.083, -0.1186, -90.0, 0.12, false);

    /**
     * The ramp across the front of the flower arms (the CAD's "rampa flower", 250 mm wide), on arms that pivot 176.75 mm
     * ahead of the wheels' centre; its thickness is estimated. How far it reaches is fitted, not measured: 30 mm further
     * from the pivot than the CAD's 176 mm, so that lowered its front edge is 14.6 in ahead of the robot's centre instead
     * of 13.1. The team's robot takes the whole stack from {@code AutoMain}'s second FLOWER, where it stops with the FLOWER
     * 12.0 in ahead, and with the CAD's reach no ball climbs to the roller from there. 25 to 35 mm takes the stack without
     * losing a piece at the first FLOWER, 45 mm loses one (docs/robots/vortex.md).
     */
    public static final RobotSpec.Plate VORTEX_FLOWER_RAMP = new RobotSpec.Plate(
            new Vec3(0.031, 0.125, 0.004), new Vec3(0.17675, 0.0, -0.0157), new Vec3(0.206, 0.0, 0.0), Math.PI);

    /** Vortex's Limelight: not in the CAD (only its mount is), so estimated: at the front, looking forward 20 degrees up. */
    public static final CameraMount VORTEX_CAMERA = new CameraMount(0.17, 0.0, 0.06, 0.0, 20.0, 0.0);

    private RobotProfiles() {}

    /** The id of the field that is BIOBUZZ's with Vortex's robot on it. */
    public static final String VORTEX_FIELD = "vortex";

    /** The id of the picture the window draws Vortex's robot with. */
    public static final String VORTEX_PICTURE = "vortex";

    /** The robot a field has: BIOBUZZ's on its field, Vortex's on its BIOBUZZ field, Hornet's on any other. */
    public static RobotSpec forField(String fieldId) {
        if (VORTEX_FIELD.equals(fieldId)) {
            return vortex();
        }
        return "biobuzz".equals(fieldId) ? biobuzz() : hornet();
    }

    /** Hornet 2026, the fitted DECODE robot; its 435 rpm Yellow Jackets are the 6000 rpm motor behind 13.7:1. */
    public static RobotSpec hornet() {
        double intakeRatio = 13.7;
        double conveyorRatio = 13.7;
        Map<String, Motor> motors = new LinkedHashMap<>();
        motors.put("frontLeft", wheel(0, WheelPosition.FRONT_LEFT, -1));
        motors.put("backLeft", wheel(1, WheelPosition.REAR_LEFT, -1));
        motors.put("frontRight", wheel(2, WheelPosition.FRONT_RIGHT, 1));
        motors.put("backRight", wheel(3, WheelPosition.REAR_RIGHT, 1));
        motors.put("shooterLeft", shaft(0, YELLOW_JACKET, 2.5e-4, 8.0e-5));
        motors.put("shooterRight", shaft(1, YELLOW_JACKET, 2.5e-4, 8.0e-5));
        motors.put("intake", shaft(2, YELLOW_JACKET, 2.0e-4 / (intakeRatio * intakeRatio), rollerFriction(YELLOW_JACKET)));
        motors.put("upMotor", shaft(3, YELLOW_JACKET, 1.0e-4 / (conveyorRatio * conveyorRatio), rollerFriction(YELLOW_JACKET)));

        double pathLength = new StorageSpec(STORAGE, DECODE_CAPACITY, DECODE_PATH, List.of()).lengthMeters();
        StorageSpec storage = new StorageSpec(
                STORAGE, DECODE_CAPACITY, DECODE_PATH,
                List.of(
                        new StorageSpec.Drive("intake", 0.025 / intakeRatio, 1, 0.0, 0.20),
                        new StorageSpec.Drive("upMotor", 0.02 / conveyorRatio, -1, 0.15, pathLength)));
        CaptureSpec capture = new CaptureSpec(
                INTAKE, STORAGE, new Volume(new Vec3(0.30, 0.0, -0.12), new Vec3(0.06, 0.20, 0.07)),
                List.of(Condition.atLeast("intake", 10.0 * intakeRatio)), 0.10, 0.15);
        LaunchSpec launch = new LaunchSpec(
                LAUNCHER, STORAGE, List.of(Condition.atMost("upMotor", -20.0 * conveyorRatio)),
                List.of(new LaunchSpec.Wheel("shooterLeft", 0.05, 1), new LaunchSpec.Wheel("shooterRight", 0.05, 1)),
                0.49, new Vec3(0.5736, 0.0, 0.8192), 0.3);

        Joints joints = new Joints(
                "intake", 1, intakeRatio,
                "upMotor", -1, conveyorRatio,
                "shooterLeft", 1, 1.0,
                List.of());

        return new RobotSpec(
                "Hornet 2026 (estimated)",
                hubs(),
                hornetChassis(),
                motors,
                Map.of(),
                null,
                List.of(storage),
                List.of(capture),
                List.of(launch),
                new ImuMount("UP", "FORWARD"),
                List.of(new ColorSensor("upSensor", CONTROL_HUB, 2, -0.12, 0.09, 0.26, -90.0)),
                new Limelight(new CameraMount(0.16, 0.0, 0.25, 0.0, 20.0, 0.0), "field", "1280x960", false),
                joints);
    }

    /**
     * BIOBUZZ's robot: SWYFT Spike drive motors at 12.7:1 on 112 mm wheels, Yellow Jackets 2.5:1 to the intake and the
     * indexer and 43:30 to the flywheels, two 6 V Axon Mini Mk2 servos ({@code turretLeft} and {@code turretRight})
     * turning the turret 1.53 turns to its one, two through-bore encoders on the turret, a Super Speed hood and
     * stopper, and colibri arms on 300-degree Torque servos (left mirrored so closed 0.05 stows up and open 0.49 lowers
     * to the FLOWER). The sensors sit where the first and fourth ball of the queue wait, on the left wall looking
     * right.
     */
    public static RobotSpec biobuzz() {
        double intakeRatio = 2.5;
        double indexerRatio = 2.5;
        double shooterRatio = 43.0 / 30.0;
        double turretAxisX = 3.522 * 0.0254;

        Map<String, Motor> motors = new LinkedHashMap<>();
        motors.put("lf", wheel(0, WheelPosition.FRONT_LEFT, -1));
        motors.put("lr", wheel(1, WheelPosition.REAR_LEFT, -1));
        motors.put("rf", wheel(2, WheelPosition.FRONT_RIGHT, 1));
        motors.put("rr", wheel(3, WheelPosition.REAR_RIGHT, 1));
        motors.put("intake", shaft(0, YELLOW_JACKET, 4.0e-5 / (intakeRatio * intakeRatio), rollerFriction(YELLOW_JACKET)));
        motors.put("indexer", shaft(1, YELLOW_JACKET, 1.0e-4 / (indexerRatio * indexerRatio), rollerFriction(YELLOW_JACKET)));
        motors.put("shooterLeft", shaft(2, YELLOW_JACKET, 2.5e-4, 5.54e-5));
        motors.put("shooterRight", shaft(3, YELLOW_JACKET, 2.5e-4, 5.54e-5));

        Map<String, Servo> servos = new LinkedHashMap<>();
        servos.put("turretLeft", new Servo(CONTROL_HUB, 0, ServoCatalog.AXON_MINI_MK2_6V));
        servos.put("turretRight", new Servo(CONTROL_HUB, 5, ServoCatalog.AXON_MINI_MK2_6V));
        servos.put("hood", new Servo(CONTROL_HUB, 1, ServoCatalog.GOBILDA_SUPER_SPEED, true, false));
        servos.put("brake", new Servo(CONTROL_HUB, 2, ServoCatalog.GOBILDA_SUPER_SPEED, true, false));
        servos.put("colibriLeft", new Servo(CONTROL_HUB, 3, ServoCatalog.GOBILDA_TORQUE, true, true));
        servos.put("colibriRight", new Servo(CONTROL_HUB, 4, ServoCatalog.GOBILDA_TORQUE, true, false));

        Turret turret = new Turret(
                List.of("turretLeft", "turretRight"), 1.53, 1, turretAxisX, 0.0, true,
                List.of(
                        new TurretEncoder(5, ThroughBoreEncoder.V1, 5.5, 0.0, true),
                        new TurretEncoder(4, ThroughBoreEncoder.V1, 44.0 / 7.0, 0.45605 * 360.0, true)));

        double pathLength = new StorageSpec(STORAGE, BIOBUZZ_CAPACITY, BIOBUZZ_PATH, List.of()).lengthMeters();
        StorageSpec storage = new StorageSpec(
                STORAGE, BIOBUZZ_CAPACITY, BIOBUZZ_PATH,
                List.of(
                        new StorageSpec.Drive("intake", 0.025 / intakeRatio, -1, 0.0, 0.24),
                        new StorageSpec.Drive("indexer", 0.02 / indexerRatio, -1, 0.15, pathLength)),
                new StorageSpec.Turned(BIOBUZZ_TURNED_FROM_POINT, turretAxisX, 0.0),
                new StorageSpec.Gate(BIOBUZZ_GATE_POINT, "brake", STOPPER_OPEN_RADIANS));
        CaptureSpec capture = new CaptureSpec(
                INTAKE, STORAGE, new Volume(new Vec3(0.25, 0.0, -0.12), new Vec3(0.06, 0.23, 0.07)),
                List.of(Condition.atMost("intake", -10.0 * intakeRatio)), 0.06, 0.085);
        LaunchSpec launch = new LaunchSpec(
                LAUNCHER, STORAGE,
                List.of(Condition.atMost("indexer", -20.0 * indexerRatio)),
                List.of(
                        new LaunchSpec.Wheel("shooterLeft", BIOBUZZ_FLYWHEEL_RADIUS_M / shooterRatio, 1),
                        new LaunchSpec.Wheel("shooterRight", BIOBUZZ_FLYWHEEL_RADIUS_M / shooterRatio, 1)),
                0.70, new Vec3(0.5736, 0.0, 0.8192), 0.3,
                turret.aim(),
                new LaunchSpec.Hood("hood", HOOD_RATIO, HOOD_BASE_ELEVATION_RADIANS, HOOD_RANGE_RADIANS, BIOBUZZ_EXIT),
                BIOBUZZ_EXIT.at(BIOBUZZ_FIXED_ELEVATION_RADIANS, 1.0, 0.0));

        Joints joints = new Joints(
                "intake", -1, intakeRatio,
                "indexer", -1, indexerRatio,
                "shooterLeft", 1, shooterRatio,
                List.of(
                        new ServoJoint(RobotJoint.HOOD, "hood", HOOD_RATIO, HOOD_REST_RADIANS, HOOD_RANGE_RADIANS),
                        new ServoJoint(RobotJoint.STOPPER, "brake", STOPPER_RATIO, 0.0),
                        new ServoJoint(RobotJoint.COLIBRI_LEFT, "colibriLeft", COLIBRI_RATIO, COLIBRI_REST_RADIANS),
                        new ServoJoint(RobotJoint.COLIBRI_RIGHT, "colibriRight", COLIBRI_RATIO, COLIBRI_REST_RADIANS)));

        return new RobotSpec(
                "BIOBUZZ",
                hubs(),
                biobuzzChassis(),
                motors,
                servos,
                turret,
                List.of(storage),
                List.of(capture),
                List.of(launch),
                new ImuMount("UP", "FORWARD"),
                List.of(
                        new ColorSensor("upperSensor", CONTROL_HUB, 2, 0.089, 0.065, 0.060, -90.0),
                        new ColorSensor("lowerSensor", EXPANSION_HUB, 0, 0.187, 0.065, -0.112, -90.0)),
                new Limelight(BIOBUZZ_CAMERA, "field", "1280x960", true),
                joints);
    }

    /**
     * Vortex 23481's robot, from its CAD and team code: bare goBILDA motors at 12:1 (9-tooth pinions on 108-tooth gears)
     * on 104 mm mecanum wheels, a 1620 rpm intake and indexer, two motors on the flywheel, two servos turning the turret
     * through 320 degrees, a hood, a stopper across the column, flower arms carrying a ramp, a laser that sees the fourth
     * piece, and a Limelight. The hardware names are the team code's; which port each is on is not in the code, so the
     * ports are chosen.
     */
    public static RobotSpec vortex() {
        double intakeRatio = 3.7;
        double indexerRatio = 3.7;

        Map<String, Motor> motors = new LinkedHashMap<>();
        motors.put("FL", wheel(0, WheelPosition.FRONT_LEFT, 1));
        motors.put("BL", wheel(1, WheelPosition.REAR_LEFT, 1));
        motors.put("FR", wheel(2, WheelPosition.FRONT_RIGHT, -1));
        motors.put("BR", wheel(3, WheelPosition.REAR_RIGHT, -1));
        motors.put("Intake", shaft(0, YELLOW_JACKET, 6.0e-5 / (intakeRatio * intakeRatio), rollerFriction(YELLOW_JACKET)));
        motors.put("indexer", shaft(1, YELLOW_JACKET, 4.0e-5 / (indexerRatio * indexerRatio), rollerFriction(YELLOW_JACKET)));
        motors.put("S1", shaft(2, YELLOW_JACKET, VORTEX_FLYWHEEL_INERTIA_KGM2, VORTEX_FLYWHEEL_DRAG_NMS_PER_RAD));
        motors.put("S2", shaft(3, YELLOW_JACKET, VORTEX_FLYWHEEL_INERTIA_KGM2, VORTEX_FLYWHEEL_DRAG_NMS_PER_RAD));

        Map<String, Servo> servos = new LinkedHashMap<>();
        servos.put("turret", new Servo(CONTROL_HUB, 0, ServoCatalog.AXON_MINI_PLUS, true, false));
        servos.put("turret2", new Servo(CONTROL_HUB, 1, ServoCatalog.AXON_MINI_PLUS, true, false));
        servos.put("hood", new Servo(CONTROL_HUB, 2, ServoCatalog.AXON_MINI_PLUS, true, false));
        servos.put("Stopper", new Servo(CONTROL_HUB, 3, ServoCatalog.AXON_MINI_PLUS, true, false));
        servos.put("flowerL", new Servo(CONTROL_HUB, 4, ServoCatalog.AXON_MINI_PLUS, true, false));
        servos.put("flowerR", new Servo(CONTROL_HUB, 5, ServoCatalog.AXON_MINI_PLUS, true, true));
        servos.put("led", new Servo(EXPANSION_HUB, 0, ServoCatalog.AXON_MINI_PLUS, true, false));

        Turret turret = new Turret(
                List.of("turret", "turret2"), VORTEX_TURRET_RATIO, 1, VORTEX_TURRET_AXIS_X, 0.0, false, List.of(),
                VORTEX_TURRET_ZERO_RADIANS);

        double pathLength = new StorageSpec(STORAGE, VORTEX_CAPACITY, VORTEX_PATH, List.of()).lengthMeters();
        StorageSpec storage = new StorageSpec(
                STORAGE, VORTEX_CAPACITY, VORTEX_PATH,
                List.of(
                        // The code sets the intake FORWARD and the indexer REVERSE (since the team's commit 84e92ea; the
                        // other way round before), so positive power turns the intake and negative power the indexer inward.
                        new StorageSpec.Drive("Intake", 0.025 / intakeRatio, 1, 0.0, 0.24),
                        new StorageSpec.Drive("indexer", 0.02 / indexerRatio, -1, 0.20, pathLength)),
                new StorageSpec.Turned(VORTEX_GATE_POINT, VORTEX_TURRET_AXIS_X, 0.0),
                new StorageSpec.Gate(VORTEX_GATE_POINT, "Stopper", VORTEX_STOPPER_OPEN_RADIANS));
        // The front roller's wheels span 278 mm in the CAD (2" vectored wheels out to 139 mm either side of the middle, which
        // draw a piece in from there to the column), so it takes a piece whose centre is within 139 mm of the middle.
        CaptureSpec capture = new CaptureSpec(
                INTAKE, STORAGE, new Volume(new Vec3(0.225, 0.0, -0.124), new Vec3(0.05, 0.139, 0.05)),
                List.of(Condition.atLeast("Intake", 10.0 * intakeRatio)), 0.06, 0.085);
        LaunchSpec launch = new LaunchSpec(
                LAUNCHER, STORAGE,
                List.of(Condition.atMost("indexer", -20.0 * indexerRatio)),
                List.of(
                        new LaunchSpec.Wheel("S1", VORTEX_LAUNCH_RADIUS_M, -1),
                        new LaunchSpec.Wheel("S2", VORTEX_LAUNCH_RADIUS_M, -1)),
                VORTEX_LAUNCH_EFFICIENCY, new Vec3(0.5, 0.0, 0.866), 0.3,
                turret.aim(),
                new LaunchSpec.Hood("hood", VORTEX_HOOD_RATIO, VORTEX_HOOD_BASE_ELEVATION_RADIANS, VORTEX_HOOD_RANGE_RADIANS),
                VORTEX_MUZZLE);

        Joints joints = new Joints(
                "Intake", 1, intakeRatio,
                "indexer", -1, indexerRatio,
                "S1", -1, VORTEX_FLYWHEEL_RATIO,
                List.of(
                        new ServoJoint(RobotJoint.HOOD, "hood", VORTEX_HOOD_RATIO, 0.0, VORTEX_HOOD_RANGE_RADIANS),
                        new ServoJoint(RobotJoint.STOPPER, "Stopper", 1.0, 0.0),
                        new ServoJoint(RobotJoint.COLIBRI_LEFT, "flowerL", 1.0, VORTEX_FLOWER_REST_RADIANS),
                        new ServoJoint(RobotJoint.COLIBRI_RIGHT, "flowerR", 1.0, VORTEX_FLOWER_REST_RADIANS)),
                VORTEX_FLOWER_RAMP);

        return new RobotSpec(
                "Vortex 23481",
                hubs(),
                vortexChassis(),
                motors,
                servos,
                turret,
                List.of(storage),
                List.of(capture),
                List.of(launch),
                new ImuMount("UP", "FORWARD"),
                List.of(),
                new Limelight(VORTEX_CAMERA, "field", "1280x960", false),
                joints,
                List.of(VORTEX_LASER),
                VORTEX_PICTURE);
    }

    private static List<HardwareDirectory.Hub> hubs() {
        return List.of(
                new HardwareDirectory.Hub(CONTROL_HUB, "Control Hub", true, true),
                new HardwareDirectory.Hub(EXPANSION_HUB, "Expansion Hub " + EXPANSION_HUB, false, false));
    }

    private static MecanumConfig hornetChassis() {
        MecanumConfig generic = MecanumConfig.generic18Inch();
        return new MecanumConfig(
                11.3, generic.lengthM(), generic.widthM(), generic.heightM(), generic.groundClearanceM(),
                generic.comHeightM(), 96.0 / 2000.0,
                generic.wheelbaseM(), generic.trackM(),
                MotorCatalog.motor(YELLOW_JACKET, 13.7), generic.wheelInertiaKgM2(),
                0.0034, generic.tireStiffnessNPerM(),
                generic.tireDampingNsPerM(), generic.tractionFriction(), generic.slipStiffnessNsPerM(),
                0.5, 2.2, 0.12, 0.053);
    }

    private static MecanumConfig biobuzzChassis() {
        MecanumConfig generic = MecanumConfig.generic18Inch();
        return new MecanumConfig(
                11.3, 0.409, generic.widthM(), generic.heightM(), generic.groundClearanceM(),
                generic.comHeightM(), 112.0 / 2000.0,
                0.2424, 0.3544,
                MotorCatalog.motor(MotorCatalog.SWYFT_SPIKE, 12.7), generic.wheelInertiaKgM2(),
                0.0102, generic.tireStiffnessNPerM(),
                generic.tireDampingNsPerM(), 1.30, generic.slipStiffnessNsPerM(),
                0.5, 1.65, 0.075, 0.046);
    }

    /**
     * Vortex's chassis: the CAD's frame, 393 by 293 mm, centred on its wheels (it reaches 41 mm further forward than
     * back, which the box does not); 104 mm wheels 185.5 mm apart front to back and 241 mm side to side; bare motors at
     * 12:1. The mass is estimated (the CAD has none). The wheel damping and friction and the roller drag and rolling
     * resistance are fitted to the four numbers Pedro's Foresight tuner measured on the robot (78.8 and 62.5 in/s at full
     * power, 25.5 and 65.3 in/s^2 coasting, in the team's {@code Constants}); the rest is BIOBUZZ's, whose drive is
     * nearly the same.
     */
    private static MecanumConfig vortexChassis() {
        MecanumConfig generic = MecanumConfig.generic18Inch();
        return new MecanumConfig(
                12.5, 0.393, 0.293, 0.30, 0.010,
                generic.comHeightM(), 104.0 / 2000.0,
                0.1855, 0.241,
                MotorCatalog.motor(YELLOW_JACKET, 12.0), generic.wheelInertiaKgM2(),
                0.0100, generic.tireStiffnessNPerM(),
                generic.tireDampingNsPerM(), 1.30, generic.slipStiffnessNsPerM(),
                0.5, 1.29, 0.058, 0.059);
    }

    private static Motor wheel(int port, WheelPosition position, int polarity) {
        return new Motor(CONTROL_HUB, port, null, new Wheel(position, polarity), null);
    }

    private static Motor shaft(int port, String model, double loadInertiaKgM2, double frictionNmsPerRad) {
        return new Motor(EXPANSION_HUB, port, model, null, new Shaft(loadInertiaKgM2, frictionNmsPerRad));
    }

    /** The viscous drag that holds a bare Yellow Jacket at {@code ticksPerSecond} on full power: what its curve has left there. */
    private static double flywheelDrag(double ticksPerSecond) {
        DcMotor motor = MotorCatalog.motor(YELLOW_JACKET);
        double speed = ticksPerSecond / 28.0 * 2.0 * Math.PI;
        return motor.stallTorqueNm() * (1.0 - speed / motor.freeSpeedRadPerSec()) / speed;
    }

    /** Five percent of the motor's own curve (stall torque over free speed), estimated for rollers. */
    private static double rollerFriction(String model) {
        DcMotor catalogue = MotorCatalog.motor(model);
        return 0.05 * catalogue.stallTorqueNm() / catalogue.freeSpeedRadPerSec();
    }
}

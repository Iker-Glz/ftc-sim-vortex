package dev.ftcsim.simulator.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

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
import dev.ftcsim.simulator.robot.RobotSpec.Limelight;
import dev.ftcsim.simulator.robot.RobotSpec.Motor;
import dev.ftcsim.simulator.robot.RobotSpec.Servo;
import dev.ftcsim.simulator.robot.RobotSpec.ServoJoint;
import dev.ftcsim.simulator.robot.RobotSpec.Shaft;
import dev.ftcsim.simulator.robot.RobotSpec.Turret;
import dev.ftcsim.simulator.robot.RobotSpec.TurretEncoder;
import dev.ftcsim.simulator.robot.RobotSpec.Wheel;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;

/** Every number of the two built-in robots, spelled out, so that a change to any of them fails here and is made on purpose. */
class RobotProfilesTest {

    private static final String BARE = MotorCatalog.GOBILDA_BARE;
    private static final List<Vec3> DECODE_PATH = List.of(
            new Vec3(0.27, 0.0, -0.10), new Vec3(0.05, 0.0, 0.0), new Vec3(-0.12, 0.0, 0.26));

    private static double rollerFriction() {
        DcMotor bare = MotorCatalog.motor(BARE);
        return 0.05 * bare.stallTorqueNm() / bare.freeSpeedRadPerSec();
    }

    private static Motor wheel(int port, WheelPosition position, int polarity) {
        return new Motor(173, port, null, new Wheel(position, polarity), null);
    }

    private static Motor shaft(int port, String model, double inertia, double friction) {
        return new Motor(2, port, model, null, new Shaft(inertia, friction));
    }

    @Test
    void hornetsProfileHasTheNumbersItWasFittedWith() {
        RobotSpec spec = RobotProfiles.hornet();

        assertEquals("Hornet 2026 (estimated)", spec.name());
        assertEquals(
                List.of(
                        new HardwareDirectory.Hub(173, "Control Hub", true, true),
                        new HardwareDirectory.Hub(2, "Expansion Hub 2", false, false)),
                spec.hubs());
        assertEquals(173, spec.parentAddress());

        MecanumConfig chassis = new MecanumConfig(
                11.3, 0.4572, 0.4572, 0.3048, 0.03, 0.08, 0.048, 0.36, 0.36, MotorCatalog.motor(BARE, 13.7), 2.3e-4,
                0.0034, 9_200, 300, 0.8, 300, 0.5, 2.2, 0.12, 0.053);
        assertEquals(chassis, spec.chassis(), "every number of the chassis");

        assertEquals(
                Map.of(
                        "frontLeft", wheel(0, WheelPosition.FRONT_LEFT, -1),
                        "backLeft", wheel(1, WheelPosition.REAR_LEFT, -1),
                        "frontRight", wheel(2, WheelPosition.FRONT_RIGHT, 1),
                        "backRight", wheel(3, WheelPosition.REAR_RIGHT, 1),
                        "shooterLeft", shaft(0, BARE, 2.5e-4, 8.0e-5),
                        "shooterRight", shaft(1, BARE, 2.5e-4, 8.0e-5),
                        "intake", shaft(2, BARE, 2.0e-4 / (13.7 * 13.7), rollerFriction()),
                        "upMotor", shaft(3, BARE, 1.0e-4 / (13.7 * 13.7), rollerFriction())),
                spec.motors());
        assertEquals(
                List.of("frontLeft", "backLeft", "frontRight", "backRight", "shooterLeft", "shooterRight", "intake", "upMotor"),
                List.copyOf(spec.motors().keySet()));
        assertTrue(spec.servos().isEmpty());
        assertNull(spec.turret());

        List<StorageSpec.Drive> drives = List.of(
                new StorageSpec.Drive("intake", 0.025 / 13.7, 1, 0.0, 0.20),
                new StorageSpec.Drive("upMotor", 0.02 / 13.7, -1, 0.15, new StorageSpec("magazine", 3, DECODE_PATH, List.of()).lengthMeters()));
        assertEquals(List.of(new StorageSpec("magazine", 3, DECODE_PATH, drives)), spec.storages());
        assertEquals(
                List.of(new CaptureSpec(
                        "front", "magazine", new Volume(new Vec3(0.30, 0.0, -0.12), new Vec3(0.06, 0.20, 0.07)),
                        List.of(Condition.atLeast("intake", 10.0 * 13.7)), 0.10, 0.15)),
                spec.captures());
        assertEquals(
                List.of(new LaunchSpec(
                        "shooter", "magazine", List.of(Condition.atMost("upMotor", -20.0 * 13.7)),
                        List.of(new LaunchSpec.Wheel("shooterLeft", 0.05, 1), new LaunchSpec.Wheel("shooterRight", 0.05, 1)),
                        0.49, new Vec3(0.5736, 0.0, 0.8192), 0.3)),
                spec.launches());
        assertEquals(List.of(new ColorSensor("upSensor", 173, 2, -0.12, 0.09, 0.26, -90.0)), spec.colorSensors());
        assertEquals(new Limelight(new CameraMount(0.16, 0.0, 0.25, 0.0, 20.0, 0.0), "field", "1280x960"), spec.limelight());
        assertEquals(new ImuMount("UP", "FORWARD"), spec.imu());
    }

    @Test
    void biobuzzsProfileHasTheTeamsCalibratedHardware() {
        RobotSpec spec = RobotProfiles.biobuzz();

        assertEquals("BIOBUZZ", spec.name());
        assertEquals(11.3, spec.chassis().massKg());
        assertEquals(112.0 / 2000.0, spec.chassis().wheelRadiusM(), 1e-12);
        assertEquals(MotorCatalog.motor(MotorCatalog.SWYFT_SPIKE, 12.7), spec.chassis().motor());
        assertEquals(
                Map.of(
                        "lf", wheel(0, WheelPosition.FRONT_LEFT, -1),
                        "lr", wheel(1, WheelPosition.REAR_LEFT, -1),
                        "rf", wheel(2, WheelPosition.FRONT_RIGHT, 1),
                        "rr", wheel(3, WheelPosition.REAR_RIGHT, 1),
                        "intake", shaft(0, BARE, 4.0e-5 / (2.5 * 2.5), rollerFriction()),
                        "indexer", shaft(1, BARE, 1.0e-4 / (2.5 * 2.5), rollerFriction()),
                        "shooterLeft", shaft(2, BARE, 2.5e-4, 5.54e-5),
                        "shooterRight", shaft(3, BARE, 2.5e-4, 5.54e-5)),
                spec.motors());
        assertEquals(
                List.of("lf", "lr", "rf", "rr", "intake", "indexer", "shooterLeft", "shooterRight"),
                List.copyOf(spec.motors().keySet()));
        assertEquals(
                Map.of(
                        "turretLeft", new Servo(173, 0, ServoCatalog.AXON_MINI_MK2_6V),
                        "turretRight", new Servo(173, 5, ServoCatalog.AXON_MINI_MK2_6V),
                        "hood", new Servo(173, 1, ServoCatalog.GOBILDA_SUPER_SPEED, true, false),
                        "brake", new Servo(173, 2, ServoCatalog.GOBILDA_SUPER_SPEED, true, false),
                        "colibriLeft", new Servo(173, 3, ServoCatalog.GOBILDA_TORQUE, true, true),
                        "colibriRight", new Servo(173, 4, ServoCatalog.GOBILDA_TORQUE, true, false)),
                spec.servos());
        assertEquals(
                new Turret(
                        List.of("turretLeft", "turretRight"), 1.53, 1, 3.522 * 0.0254, 0.0, true,
                        List.of(
                                new TurretEncoder(5, ThroughBoreEncoder.V1, 5.5, 0.0, true),
                                new TurretEncoder(4, ThroughBoreEncoder.V1, 44.0 / 7.0, 0.45605 * 360.0, true))),
                spec.turret());
        assertEquals(new ImuMount("UP", "FORWARD"), spec.imu());
        CameraMount camera = spec.limelight().mount();
        assertEquals((3.522 + 5.434666889764) * 0.0254, camera.x(), 1e-12);
        assertEquals(0.0, camera.y());
        assertEquals(16.96944346457 * 0.0254 - 0.1824, camera.z(), 1e-12);
        assertEquals(0.0, camera.yawDegrees());
        assertEquals(41.0, camera.pitchDegrees());
        assertEquals(0.0, camera.rollDegrees());
        assertTrue(spec.limelight().onTurret());
        assertEquals(
                List.of(
                        new ColorSensor("upperSensor", 173, 2, 0.089, 0.065, 0.060, -90.0),
                        new ColorSensor("lowerSensor", 2, 0, 0.187, 0.065, -0.112, -90.0)),
                spec.colorSensors());
        assertEquals(
                List.of(
                        new ServoJoint(RobotJoint.HOOD, "hood", RobotProfiles.HOOD_RATIO, RobotProfiles.HOOD_REST_RADIANS, RobotProfiles.HOOD_RANGE_RADIANS),
                        new ServoJoint(RobotJoint.STOPPER, "brake", RobotProfiles.STOPPER_RATIO, 0.0),
                        new ServoJoint(RobotJoint.COLIBRI_LEFT, "colibriLeft", RobotProfiles.COLIBRI_RATIO, RobotProfiles.COLIBRI_REST_RADIANS),
                        new ServoJoint(RobotJoint.COLIBRI_RIGHT, "colibriRight", RobotProfiles.COLIBRI_RATIO, RobotProfiles.COLIBRI_REST_RADIANS)),
                spec.joints().servos());
    }

    @Test
    void vortexsProfileHasTheHardwareOfItsCadAndTeamCode() {
        RobotSpec spec = RobotProfiles.vortex();

        assertEquals("Vortex 23481", spec.name());
        MecanumConfig chassis = spec.chassis();
        assertEquals(12.5, chassis.massKg());
        assertEquals(0.393, chassis.lengthM());
        assertEquals(0.293, chassis.widthM());
        assertEquals(0.052, chassis.wheelRadiusM(), 1e-12);
        assertEquals(0.1855, chassis.wheelbaseM());
        assertEquals(0.241, chassis.trackM());
        assertEquals(0.30, chassis.heightM());
        assertEquals(0.010, chassis.groundClearanceM());
        assertEquals(MotorCatalog.motor(BARE, 12.0), chassis.motor());
        // Fitted to the Foresight tuner's 78.8 and 62.5 in/s and -25.5 and -65.3 in/s^2 (DrivetrainCalibrationTest).
        assertEquals(0.0100, chassis.wheelDampingNmsPerRad());
        assertEquals(1.30, chassis.tractionFriction());
        assertEquals(0.5, chassis.rollerFriction());
        assertEquals(1.29, chassis.rollerViscousNsPerM());
        assertEquals(0.058, chassis.wheelFrictionNm());
        assertEquals(0.059, chassis.rollerRollingResistance());
        assertEquals(
                Map.of(
                        "FL", wheel(0, WheelPosition.FRONT_LEFT, 1),
                        "BL", wheel(1, WheelPosition.REAR_LEFT, 1),
                        "FR", wheel(2, WheelPosition.FRONT_RIGHT, -1),
                        "BR", wheel(3, WheelPosition.REAR_RIGHT, -1),
                        "Intake", shaft(0, BARE, 6.0e-5 / (3.7 * 3.7), rollerFriction()),
                        "indexer", shaft(1, BARE, 4.0e-5 / (3.7 * 3.7), rollerFriction()),
                        "S1", shaft(2, BARE, RobotProfiles.VORTEX_FLYWHEEL_INERTIA_KGM2, RobotProfiles.VORTEX_FLYWHEEL_DRAG_NMS_PER_RAD),
                        "S2", shaft(3, BARE, RobotProfiles.VORTEX_FLYWHEEL_INERTIA_KGM2, RobotProfiles.VORTEX_FLYWHEEL_DRAG_NMS_PER_RAD)),
                spec.motors());
        assertEquals(
                Map.of(
                        "turret", new Servo(173, 0, ServoCatalog.AXON_MINI_PLUS, true, false),
                        "turret2", new Servo(173, 1, ServoCatalog.AXON_MINI_PLUS, true, false),
                        "hood", new Servo(173, 2, ServoCatalog.AXON_MINI_PLUS, true, false),
                        "Stopper", new Servo(173, 3, ServoCatalog.AXON_MINI_PLUS, true, false),
                        "flowerL", new Servo(173, 4, ServoCatalog.AXON_MINI_PLUS, true, false),
                        "flowerR", new Servo(173, 5, ServoCatalog.AXON_MINI_PLUS, true, true),
                        "led", new Servo(2, 0, ServoCatalog.AXON_MINI_PLUS, true, false)),
                spec.servos());

        // The team code sends 0.5 + angle / 320 to both servos: 0.5 faces forward.
        Turret turret = spec.turret();
        assertEquals(new Turret(List.of("turret", "turret2"), 1.2, 1, -0.02365, 0.0, false, List.of(), Math.toRadians(150.0)), turret);
        assertEquals(0.0, turret.aim().yawRadians(0.5 * Math.toRadians(300.0)), 1e-12);
        // The code sends servo degrees out of 320 to servos that travel 300; the CAD's 1.2 gearing turns the turret five sixths
        // of the servo, so the code's 90 degrees turn the turret 90 / 1.28.
        assertEquals(Math.toRadians(90.0 / 1.28), turret.aim().yawRadians((0.5 + 90.0 / 320.0) * Math.toRadians(300.0)), 1e-12, "the code's 90 degrees");
        assertEquals(Math.toRadians(-110.0 / 1.28), turret.aim().yawRadians((0.5 - 110.0 / 320.0) * Math.toRadians(300.0)), 1e-12, "the code's -110 degrees");

        LaunchSpec launch = spec.launches().getFirst();
        assertEquals(
                List.of(new LaunchSpec.Wheel("S1", 0.0567, -1), new LaunchSpec.Wheel("S2", 0.0567, -1)), launch.wheels(),
                "the team code reverses both shooter motors");
        assertEquals(0.70, launch.efficiency());
        assertEquals(new LaunchSpec.Hood("hood", 30.0, Math.toRadians(50.0), Math.toRadians(10.0)), launch.hood());
        assertEquals(new Vec3(-0.020, 0.0, 0.148), launch.muzzle());
        assertEquals(List.of(Condition.atMost("indexer", -20.0 * 3.7)), launch.active());
        assertEquals(turret.aim(), launch.turret());
        // 640 ticks a second of a 28-count motor, the team's target speed, sends a piece out at 5.7 m/s.
        assertEquals(5.7, 640.0 / 28.0 * 2 * Math.PI * 0.0567 * 0.70, 0.01);
        // The flywheel's drag leaves the motor's curve nothing at full power and 1192 ticks/s, where the team's KV puts it.
        DcMotor bare = MotorCatalog.motor(BARE);
        double fullPower = 1.0 / 0.000839 / 28.0 * 2 * Math.PI;
        assertEquals(bare.stallTorqueNm() * (1 - fullPower / bare.freeSpeedRadPerSec()),
                RobotProfiles.VORTEX_FLYWHEEL_DRAG_NMS_PER_RAD * fullPower, 1e-12);
        assertEquals(5.0e-4, RobotProfiles.VORTEX_FLYWHEEL_INERTIA_KGM2);

        StorageSpec storage = spec.storages().getFirst();
        assertEquals(4, storage.capacity());
        assertEquals(new StorageSpec.Gate(4, "Stopper", Math.toRadians(0.725 * 300.0)), storage.gate());
        assertEquals(new StorageSpec.Turned(4, -0.02365, 0.0), storage.turned());
        assertEquals(
                List.of(
                        new Vec3(0.200, 0.0, -0.124), new Vec3(0.139, 0.0, -0.103), new Vec3(0.002, 0.0, -0.040),
                        new Vec3(-0.02365, 0.0, -0.020), new Vec3(-0.02365, 0.0, 0.016), new Vec3(-0.02365, 0.0, 0.100)),
                storage.path());
        assertEquals(
                List.of(
                        new StorageSpec.Drive("Intake", 0.025 / 3.7, 1, 0.0, 0.24),
                        new StorageSpec.Drive("indexer", 0.02 / 3.7, -1, 0.20, storage.lengthMeters())),
                storage.drives(), "the team code reverses the indexer motor, not the intake");
        assertEquals(
                new CaptureSpec("front", "magazine", new Volume(new Vec3(0.225, 0.0, -0.124), new Vec3(0.05, 0.139, 0.05)),
                        List.of(Condition.atLeast("Intake", 10.0 * 3.7)), 0.06, 0.085),
                spec.captures().getFirst());

        assertEquals(List.of(new RobotSpec.DigitalSensor("laser", 173, 0, 0.1345, 0.083, -0.1186, -90.0, 0.12, false)), spec.digitalSensors());
        assertEquals(new ImuMount("UP", "FORWARD"), spec.imu());
        assertEquals(new Limelight(new CameraMount(0.17, 0.0, 0.06, 0.0, 20.0, 0.0), "field", "1280x960", false), spec.limelight());
        assertEquals(List.of(), spec.colorSensors());
        assertEquals(
                List.of(
                        new ServoJoint(RobotJoint.HOOD, "hood", 30.0, 0.0, Math.toRadians(10.0)),
                        new ServoJoint(RobotJoint.STOPPER, "Stopper", 1.0, 0.0),
                        new ServoJoint(RobotJoint.COLIBRI_LEFT, "flowerL", 1.0, Math.toRadians(-95.0)),
                        new ServoJoint(RobotJoint.COLIBRI_RIGHT, "flowerR", 1.0, Math.toRadians(-95.0))),
                spec.joints().servos());
        assertEquals(
                new RobotSpec.Plate(new Vec3(0.031, 0.125, 0.004), new Vec3(0.17675, 0.0, -0.0157), new Vec3(0.206, 0.0, 0.0), Math.PI),
                spec.joints().plate());
        assertEquals("vortex", spec.picture());
    }

    @Test
    void theFieldChoosesTheProfile() {
        assertEquals(RobotProfiles.biobuzz(), RobotProfiles.forField("biobuzz"));
        assertEquals(RobotProfiles.vortex(), RobotProfiles.forField("vortex"));
        assertEquals(RobotProfiles.hornet(), RobotProfiles.forField("decode"));
        assertEquals(RobotProfiles.hornet(), RobotProfiles.forField("none"));
        assertEquals(RobotSpec.Plate.BIOBUZZ_PRINT, RobotProfiles.biobuzz().joints().plate(), "BIOBUZZ's colibri arms swing its print");
        assertNull(RobotProfiles.hornet().joints().plate());
        assertEquals("", RobotProfiles.biobuzz().picture());
        assertEquals(List.of(), RobotProfiles.biobuzz().digitalSensors());
    }
}

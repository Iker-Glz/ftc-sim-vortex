package dev.ftcsim.simulator.robot;

import dev.ftcsim.contracts.hardware.HardwareDirectory;
import dev.ftcsim.contracts.snapshot.RobotJoint;
import dev.ftcsim.contracts.world.Vec3;
import dev.ftcsim.mechanisms.CaptureSpec;
import dev.ftcsim.mechanisms.LaunchSpec;
import dev.ftcsim.mechanisms.Mechanisms;
import dev.ftcsim.mechanisms.PlantView;
import dev.ftcsim.mechanisms.StorageSpec;
import dev.ftcsim.physics.MecanumConfig;
import dev.ftcsim.physics.PieceSpec;
import dev.ftcsim.physics.WheelPosition;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * What the rig and the mechanisms are built from, produced by {@link RobotProfiles}. The hubs and which motor is on
 * which port, the chassis body, the specs of the mechanisms that handle game pieces, and where the sensors that depend
 * on the robot are.
 *
 * @param name        the robot's name
 * @param hubs        the REV hubs, the parent first
 * @param chassis     the drivetrain body, or null if the robot has no wheels
 * @param motors      by the name robot code uses, in the order they were mapped
 * @param servos      the continuous-rotation servos, by the name robot code uses
 * @param turret      the robot's turret, or null if it has none
 * @param storages    the paths pieces are carried along
 * @param captures    the intakes
 * @param launches    the launchers
 * @param imu         how the Control Hub's IMU is mounted
 * @param colorSensors the colour sensors, each found by its name; none if the robot has none
 * @param limelight   the Limelight's mount and pipeline
 * @param joints      what the window's picture of the robot follows
 * @param digitalSensors the beam sensors on the hubs' digital channels, each found by its name; none if the robot has none
 * @param picture     the id of the picture the window draws the robot with ({@code RobotInfo#model}), or empty to let the
 *                    window choose: the BIOBUZZ picture for a robot with a turret, a box for one without
 */
public record RobotSpec(
        String name,
        List<HardwareDirectory.Hub> hubs,
        MecanumConfig chassis,
        Map<String, Motor> motors,
        Map<String, Servo> servos,
        Turret turret,
        List<StorageSpec> storages,
        List<CaptureSpec> captures,
        List<LaunchSpec> launches,
        ImuMount imu,
        List<ColorSensor> colorSensors,
        Limelight limelight,
        Joints joints,
        List<DigitalSensor> digitalSensors,
        String picture) {

    public RobotSpec {
        hubs = List.copyOf(hubs);
        motors = Collections.unmodifiableMap(new LinkedHashMap<>(motors));
        servos = Collections.unmodifiableMap(new LinkedHashMap<>(servos));
        storages = List.copyOf(storages);
        captures = List.copyOf(captures);
        launches = List.copyOf(launches);
        colorSensors = List.copyOf(colorSensors);
        joints = joints == null ? Joints.NONE : joints;
        digitalSensors = digitalSensors == null ? List.of() : List.copyOf(digitalSensors);
        picture = picture == null ? "" : picture;
    }

    /** A robot with no beam sensors, drawn with the picture the window chooses. */
    public RobotSpec(
            String name,
            List<HardwareDirectory.Hub> hubs,
            MecanumConfig chassis,
            Map<String, Motor> motors,
            Map<String, Servo> servos,
            Turret turret,
            List<StorageSpec> storages,
            List<CaptureSpec> captures,
            List<LaunchSpec> launches,
            ImuMount imu,
            List<ColorSensor> colorSensors,
            Limelight limelight,
            Joints joints) {
        this(name, hubs, chassis, motors, servos, turret, storages, captures, launches, imu, colorSensors, limelight, joints,
                List.of(), "");
    }

    /**
     * What the window's picture of the robot follows: the motors whose shafts turn its rollers and flywheel, and the
     * servos that move its hood, stopper and colibri arms.
     *
     * @param intake   the intake roller's motor, or null
     * @param conveyor the indexer's motor, or null
     * @param flywheel the flywheel's motor, or null
     * @param intakeRatio, conveyorRatio, flywheelRatio motor turns to one turn of the roller, the rollers and the flywheel
     * @param servos   the positional servos by the joint each moves
     * @param plate    the plate the colibri joints swing, or null for none
     */
    public record Joints(
            String intake, int intakeSign, double intakeRatio, String conveyor, int conveyorSign, double conveyorRatio, String flywheel,
            int flywheelSign, double flywheelRatio, List<ServoJoint> servos, Plate plate) {

        /** A robot whose picture has nothing to follow. */
        public static final Joints NONE = new Joints(null, 1, 1.0, null, 1, 1.0, null, 1, 1.0, List.of(), null);

        public Joints {
            servos = List.copyOf(servos);
        }

        /** Joints whose colibri servos, if there are any, swing BIOBUZZ's plate. */
        public Joints(
                String intake, int intakeSign, double intakeRatio, String conveyor, int conveyorSign, double conveyorRatio, String flywheel,
                int flywheelSign, double flywheelRatio, List<ServoJoint> servos) {
            this(intake, intakeSign, intakeRatio, conveyor, conveyorSign, conveyorRatio, flywheel, flywheelSign, flywheelRatio, servos,
                    servos.stream().anyMatch(s -> s.joint() == RobotJoint.COLIBRI_LEFT || s.joint() == RobotJoint.COLIBRI_RIGHT)
                            ? Plate.BIOBUZZ_PRINT : null);
        }
    }

    /**
     * A plate hinged about the chassis's lateral axis that the colibri joints swing, which pieces and field elements meet:
     * what takes the bottom POLLEN out of a FLOWER. It follows the average of the colibri joints, up to {@code maxRadians};
     * at a joint value of 0 its centre is {@code offset} from the hinge, and positive values raise its nose. Metres in the
     * robot frame.
     *
     * @param halfExtents half its depth (X), width (Y) and thickness (Z)
     * @param pivot       where the hinge is
     * @param offset      the plate's centre from the hinge with the joints at 0
     * @param maxRadians  the highest it follows the joints to
     */
    public record Plate(Vec3 halfExtents, Vec3 pivot, Vec3 offset, double maxRadians) {

        /**
         * BIOBUZZ's print across its colibri arms: it spans the two CAD noses, and its depth and thickness are estimates.
         * Above the CAD's 60-degree stowed pose the linkage rests out of the launcher's way, not behind the turret.
         */
        public static final Plate BIOBUZZ_PRINT = new Plate(
                new Vec3(0.015, 0.212, 0.004), new Vec3(0.0225, 0, -0.1034), new Vec3(0.3311, 0, -0.0700), Math.toRadians(60.0));

        public Plate {
            Objects.requireNonNull(halfExtents, "halfExtents");
            Objects.requireNonNull(pivot, "pivot");
            Objects.requireNonNull(offset, "offset");
        }
    }

    /**
     * A sensor on a hub's digital channel that looks along one ray, such as a beam-break or an infrared proximity switch:
     * it reads {@code detectedHigh} while a surface (a piece the robot carries or one on the field, a wall) is within
     * {@code rangeM} of it, and the other level otherwise. Its position is in the robot frame (metres) and it looks
     * level, {@code azimuthDegrees} from forward (90 is left).
     */
    public record DigitalSensor(
            String name, int hubAddress, int channel, double x, double y, double z, double azimuthDegrees, double rangeM,
            boolean detectedHigh) {

        public DigitalSensor {
            Objects.requireNonNull(name, "name");
            if (!(rangeM > 0)) {
                throw new IllegalArgumentException("digital sensor " + name + " needs a range above 0");
            }
        }
    }

    /**
     * A positional servo and the joint it moves: the joint's value is {@code rest + servo angle / ratio}.
     *
     * @param ratio turns of the servo for one turn of the part; above 0
     * @param rest  the joint's value in radians when the servo's shaft is at 0
     * @param limit the most the joint can turn from {@code rest}, in radians (a hard stop), or infinity
     */
    public record ServoJoint(RobotJoint joint, String servo, double ratio, double rest, double limit) {
        /** A joint with no stop short of the servo's travel. */
        public ServoJoint(RobotJoint joint, String servo, double ratio, double rest) {
            this(joint, servo, ratio, rest, Double.POSITIVE_INFINITY);
        }
    }

    /**
     * A motor port and what its motor turns: exactly one of {@code wheel} and {@code shaft}.
     *
     * @param hub   the hub address
     * @param port  0..3
     * @param model the catalogue id of a shaft's motor; null for a wheel, which has the chassis's drivetrain motor
     */
    public record Motor(int hub, int port, String model, Wheel wheel, Shaft shaft) {}

    /**
     * A drivetrain wheel.
     *
     * @param polarity +1 when positive volts roll the robot forward, -1 when the motor is mounted the other way round
     */
    public record Wheel(WheelPosition position, int polarity) {}

    /**
     * A shaft that is not a wheel: a flywheel, an intake roller, a conveyor, a turret.
     *
     * @param loadInertiaKgM2   inertia of everything the shaft turns, besides the rotor
     * @param frictionNmsPerRad viscous friction
     */
    public record Shaft(double loadInertiaKgM2, double frictionNmsPerRad) {}

    /**
     * A servo on a hub's servo port: the turret's is continuous-rotation, the mechanisms' go to positions.
     *
     * @param hub        the hub address
     * @param port       0..5
     * @param model      the catalogue id of the servo ({@link ServoCatalog})
     * @param positional whether it goes to the position it is sent, and does not turn without end
     * @param mirrored   for a positional servo, whether its travel runs the other way round
     */
    public record Servo(int hub, int port, String model, boolean positional, boolean mirrored) {

        /** A continuous-rotation servo. */
        public Servo(int hub, int port, String model) {
            this(hub, port, model, false, false);
        }
    }

    /**
     * Where the Limelight is on the robot, in the robot's frame: X forward, Y left, Z up, metres from the centre of its
     * body, and angles in degrees.
     */
    public record CameraMount(double x, double y, double z, double yawDegrees, double pitchDegrees, double rollDegrees) {}

    /**
     * An absolute encoder on the turret, read through the OctoQuad.
     *
     * @param channel            the OctoQuad port, 0 to 7
     * @param model              the id of the encoder
     * @param turnsPerTurretTurn how many turns the encoder makes for one turn of the turret
     * @param zeroOffsetDegrees  the encoder's angle, in degrees of its own turn, when the turret points forward
     * @param mirrored           whether the encoder's pulse falls instead of rising as the turret turns counter-clockwise
     */
    public record TurretEncoder(int channel, String model, double turnsPerTurretTurn, double zeroOffsetDegrees, boolean mirrored) {

        public TurretEncoder {
            Objects.requireNonNull(model, "model");
        }
    }

    /**
     * The robot's turret: what turns it, how, and what rides on it.
     *
     * @param shafts           the names of the motor(s) or servo(s) that turn it, as robot code names them
     * @param ratio            turns of each shaft for one turn of the turret
     * @param sign             +1 when the shaft turning forward turns the turret to the left (counter-clockwise seen from above)
     * @param axisX            where the turret turns about, metres ahead of the chassis centre
     * @param axisY            and metres to the left of it
     * @param cameraOnTurret   whether the Limelight turns with it
     * @param encoders         the absolute encoders on the turret, with their models spelled out
     * @param zeroShaftRadians the shaft angle at which the turret faces forward: 0 for motors and continuous servos, and for
     *                         positional servos the angle of the position robot code sends to face forward
     */
    public record Turret(
            List<String> shafts, double ratio, int sign, double axisX, double axisY, boolean cameraOnTurret,
            List<TurretEncoder> encoders, double zeroShaftRadians) {

        public Turret {
            shafts = shafts == null ? List.of() : List.copyOf(shafts);
            encoders = List.copyOf(encoders);
        }

        /** A turret that faces forward with its shafts at 0. */
        public Turret(
                List<String> shafts, double ratio, int sign, double axisX, double axisY, boolean cameraOnTurret,
                List<TurretEncoder> encoders) {
            this(shafts, ratio, sign, axisX, axisY, cameraOnTurret, encoders, 0.0);
        }

        /** A turret turned by a single motor or servo, or none if {@code shaft} is null. */
        public Turret(
                String shaft, double ratio, int sign, double axisX, double axisY, boolean cameraOnTurret,
                List<TurretEncoder> encoders) {
            this(shaft == null ? List.of() : List.of(shaft), ratio, sign, axisX, axisY, cameraOnTurret, encoders, 0.0);
        }

        /** What turns the launcher, as the mechanisms know it. */
        public LaunchSpec.Turret aim() {
            return new LaunchSpec.Turret(shafts, ratio, sign, zeroShaftRadians);
        }

        /** The turret's yaw, counter-clockwise from facing forward, when its shaft has turned {@code shaftAngleRad}. */
        public double yawRadians(double shaftAngleRad) {
            return aim().yawRadians(shaftAngleRad);
        }
    }

    /** The directions the Control Hub's logo and USB ports face, as the SDK names them. */
    public record ImuMount(String logo, String usb) {

        /** The settings of the IMU's model. */
        public Map<String, Object> settings() {
            return Map.of("mount.logo", logo, "mount.port", usb);
        }
    }

    /**
     * A colour sensor: the name robot code finds it by, the hub and I2C bus it is plugged into, and where it is in the robot
     * frame and the way it looks (0 degrees forward, 90 left).
     */
    public record ColorSensor(String name, int hubAddress, int bus, double x, double y, double z, double azimuthDegrees) {

        /** The settings of the colour sensor's model. */
        public Map<String, Object> settings() {
            return Map.of("x", x, "y", y, "z", z, "azimuthDegrees", azimuthDegrees);
        }
    }

    /**
     * The Limelight: where it is, and its pipeline 0, which finds AprilTags.
     *
     * @param fieldMap   the tags the pipeline believes in: {@code field} for the fixed tags of the field the robot stands on
     * @param resolution {@code 640x480} or {@code 1280x960}
     * @param onTurret   whether the camera turns with the turret instead of staying on the chassis
     */
    public record Limelight(CameraMount mount, String fieldMap, String resolution, boolean onTurret) {

        /** A Limelight fixed to the chassis. */
        public Limelight(CameraMount mount, String fieldMap, String resolution) {
            this(mount, fieldMap, resolution, false);
        }

        /** The settings of the camera's model. */
        public Map<String, Object> settings() {
            Map<String, Object> settings = new LinkedHashMap<>();
            settings.put("mount.x", mount.x());
            settings.put("mount.y", mount.y());
            settings.put("mount.z", mount.z());
            settings.put("mount.yawDegrees", mount.yawDegrees());
            settings.put("mount.pitchDegrees", mount.pitchDegrees());
            settings.put("mount.rollDegrees", mount.rollDegrees());
            settings.put("pipeline0.type", "apriltag");
            settings.put("pipeline0.fieldMap", fieldMap);
            settings.put("pipeline0.resolution", resolution);
            if (onTurret) {
                settings.put("mount.on", "turret");
            }
            return settings;
        }
    }

    /** The address of the hub the robot controller is connected to, which carries the sensors. */
    public int parentAddress() {
        return hubs.stream().filter(HardwareDirectory.Hub::parent).findFirst().orElse(hubs.get(0)).address();
    }

    /**
     * The mechanisms that handle game pieces, over the robot's motors.
     *
     * @param pieceSpecs the physical properties of every kind of piece of the field
     * @throws RobotException if the mechanisms name a motor the robot does not turn as a shaft
     */
    public Mechanisms mechanisms(PlantView plants, Map<Integer, PieceSpec> pieceSpecs) {
        try {
            return new Mechanisms(storages, captures, launches, plants, pieceSpecs);
        } catch (IllegalArgumentException invalid) {
            throw new RobotException("mechanisms: " + invalid.getMessage(), invalid);
        }
    }
}

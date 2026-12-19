package dev.ftcsim.acceptance;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import dev.ftcsim.contracts.field.Alliance;
import dev.ftcsim.contracts.robot.GamepadState;
import dev.ftcsim.contracts.robot.OpModeDescriptor;
import dev.ftcsim.contracts.robot.RobotPhase;
import dev.ftcsim.contracts.session.Readout;
import dev.ftcsim.contracts.snapshot.BodyState;
import dev.ftcsim.contracts.snapshot.RobotJoint;
import dev.ftcsim.contracts.world.BodyPose;
import dev.ftcsim.field.EntityIds;
import dev.ftcsim.field.FieldSetup;
import dev.ftcsim.game.biobuzz.BiobuzzField;
import dev.ftcsim.importer.pack.PreparedProgram;
import dev.ftcsim.simulator.RobotProgram;
import dev.ftcsim.simulator.SimulationSession;
import dev.ftcsim.simulator.robot.RobotProfiles;
import dev.ftcsim.simulator.robot.RobotSpec;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.stream.Collectors;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

/**
 * End-to-end check of Vortex 23481's own project on its built-in robot ({@link RobotProfiles#vortex()}) and the BIOBUZZ
 * field: every OpMode starts and stops cleanly with nothing unmapped; the main autonomous waits 1.6 s from START, shoots
 * its preloads and picks pieces up in the red corner on its way; the alliance autonomous, which waits 2.5 s from START for
 * its partner to tip the HIVE before it shoots from the far side, empties its magazine, works the FLOWER and drives its
 * path; and the TeleOp's controls move each
 * mechanism, put the preloads into the red CELL that faces up and drive the robot. The main autonomous's preloads go into
 * the CELL too, and the alliance autonomous takes the POLLEN of its FLOWER (docs/robots/vortex.md). Runs when
 * {@code -Pftcsim.vortexPackage=<folder>} is given (and, the first time, {@code -Pftcsim.vortex=<checkout>}).
 */
@Timeout(3600)
class VortexTests {

    private static final long SECOND = 1_000_000_000L;
    private static final double INCH = 0.0254;
    /** The middle of the team's Pedro Pathing field, which is 141.5 inches across from a corner ({@code RobotConstants.FIELD_SIZE}). */
    private static final double PEDRO_HALF = 141.5 / 2.0;
    private static final BiobuzzField FIELD = new BiobuzzField();

    private static void report(String line) {
        System.out.println("VORTEX> " + line);
    }

    /**
     * A pose of the team's Pedro Pathing field as x, y (metres) and heading (radians) of the simulator's field. The team's
     * red goals and the HIVE tags its Limelight looks for fix the turn: Pedro +Y is the field's -X (away from the audience)
     * and Pedro +X the field's +Y (towards the blue wall), so a red robot at Pedro y > 72 aims at the far CELL of the red
     * HIVE, the one with tags 30 to 33.
     */
    static double[] fieldPose(double pedroX, double pedroY, double pedroHeadingDegrees) {
        return new double[] {(PEDRO_HALF - pedroY) * INCH, (pedroX - PEDRO_HALF) * INCH, Math.toRadians(pedroHeadingDegrees + 90.0)};
    }

    private static TestSessions.Handle open(RobotProgram program, Alliance alliance, double[] pose) throws Exception {
        RobotSpec profile = RobotProfiles.vortex();
        return TestSessions.open(profile, program, FIELD, new FieldSetup(1, alliance), pose[0], pose[1], pose[2]);
    }

    private static int scoreCount(SimulationSession session, String label) {
        return session.score().lines().stream().filter(l -> l.label().equals(label)).mapToInt(l -> l.count()).sum();
    }

    private static int held(SimulationSession session) {
        String value = session.hardware().stream()
                .filter(r -> r.name().equals("storage magazine"))
                .map(Readout::value)
                .findFirst()
                .orElseThrow();
        return Integer.parseInt(value.substring(0, value.indexOf(' ')));
    }

    private static String readout(SimulationSession session, String name) {
        return session.hardware().stream().filter(r -> r.name().equals(name)).map(r -> r.value().split("  ")[0]).findFirst().orElse("?");
    }

    private static String telemetry(SimulationSession session, String caption) {
        return session.telemetry().lines().stream()
                .filter(line -> line.startsWith(caption + " : "))
                .map(line -> line.substring(caption.length() + 3))
                .findFirst()
                .orElse("?");
    }

    private static double jointDegrees(SimulationSession session, RobotJoint joint) {
        BodyState body = session.snapshot().bodies().stream().filter(b -> b.kind() == joint.kind()).findFirst().orElseThrow();
        return Math.toDegrees(body.x());
    }

    private static String trace(SimulationSession session) {
        BodyPose pose = session.world().bodyPose(EntityIds.CHASSIS);
        String score = session.score().lines().stream()
                .filter(l -> l.count() > 0)
                .map(l -> l.label() + ":" + l.count())
                .collect(Collectors.joining("; "));
        return String.format(Locale.ROOT,
                "t=%5.1fs field=(%.2f,%.2f,%4.0f deg) pedro=(%s,%s) turret=%4.0f deg held=%d S1=%s shooter=%s laser=%s flower=%.0f deg | %s",
                session.now() / 1e9, pose.x(), pose.y(), Math.toDegrees(pose.yaw()), telemetry(session, "Chassis X"),
                telemetry(session, "Chassis Y"), Math.toDegrees(session.rig().turretYawRadians()), held(session),
                readout(session, "S1"), telemetry(session, "Shooter Velocity"), telemetry(session, "Laser Detected"),
                jointDegrees(session, RobotJoint.COLIBRI_LEFT), score);
    }

    /**
     * Where the turret points against where the red HIVE's upward CELL is from it, in field degrees: the middle of the
     * CELL's mouth that the field's own HIVE test lobs at, at the start (the team's {@code RED_GOAL_RIGHT} is 1 inch from it).
     */
    private static String aim(SimulationSession session) {
        BodyPose pose = session.world().bodyPose(EntityIds.CHASSIS);
        double axisX = pose.x() + RobotProfiles.VORTEX_TURRET_AXIS_X * Math.cos(pose.yaw());
        double axisY = pose.y() + RobotProfiles.VORTEX_TURRET_AXIS_X * Math.sin(pose.yaw());
        double turret = Math.toDegrees(pose.yaw() + session.rig().turretYawRadians());
        double cell = Math.toDegrees(Math.atan2(-0.324 - axisY, 0.364 - axisX));
        return String.format(Locale.ROOT, "turret %.1f deg, CELL %.1f deg, off by %.1f deg", turret, cell,
                Math.IEEEremainder(turret - cell, 360.0));
    }

    private static GamepadState triggers(float left, float right) {
        return new GamepadState(0f, 0f, 0f, 0f, left, right, false, false, false, false, false, false, false, false, false, false,
                false, false, false, false, false);
    }

    private static GamepadState bumpers(boolean left, boolean right) {
        return new GamepadState(0f, 0f, 0f, 0f, 0f, 0f, false, false, false, false, false, false, false, false, left, right,
                false, false, false, false, false);
    }

    @Test
    void everyOpModeInitialisesStartsAndStopsCleanlyWithNothingUnmapped() throws Exception {
        PreparedProgram prepared = VortexFixture.prepared();
        RobotProgram program = VortexFixture.program(prepared);
        double[] start = fieldPose(52.87, 8.2, 90.0);

        List<OpModeDescriptor> opModes;
        try (TestSessions.Handle handle = open(program, Alliance.RED, start)) {
            opModes = handle.session.opModes();
        }
        report("SDK " + prepared.sdkVersion() + " lists " + opModes.size() + " OpModes: " + opModes.stream().map(OpModeDescriptor::name).toList());
        assertTrue(opModes.size() >= 10, opModes.toString());

        List<String> failures = new ArrayList<>();
        for (OpModeDescriptor opMode : opModes) {
            Alliance alliance = opMode.name().toLowerCase(Locale.ROOT).contains("blue") ? Alliance.BLUE : Alliance.RED;
            try (TestSessions.Handle handle = open(program, alliance, start)) {
                SimulationSession session = handle.session;
                session.init(opMode.name());
                session.runFor(2 * SECOND);
                // The alliance OpModes write their file and end in init, as a LinearOpMode without waitForStart does.
                if (session.phase() == RobotPhase.INIT) {
                    session.start();
                    session.runFor(3 * SECOND);
                    session.stop();
                    session.runFor(SECOND);
                }
                String outcome = String.format(Locale.ROOT, "%s: phase %s, unmapped %s, problems %s, warnings '%s', error '%s'",
                        opMode.name(), session.phase(), session.unmapped(), session.problems(),
                        session.telemetry().warnings().strip(), session.telemetry().error().strip());
                report(outcome);
                if (session.phase() != RobotPhase.IDLE || !session.unmapped().isEmpty() || !session.problems().isEmpty()
                        || !session.telemetry().error().isBlank()) {
                    failures.add(outcome);
                }
            }
        }
        assertEquals(List.of(), failures);
    }

    @Test
    void theMainAutoShootsItsPreloadsAtTheHiveAndCollectsFromTheCorner() throws Exception {
        RobotProgram program = VortexFixture.program(VortexFixture.prepared());
        // AutoMain starts at its first shooting spot on the audience side, the side the red HIVE's upward CELL opens to,
        // facing its own wall.
        double[] start = fieldPose(54.7412, 6.285, 180.0);

        try (TestSessions.Handle handle = open(program, Alliance.RED, start)) {
            SimulationSession session = handle.session;
            session.armMatch("AutoMain", "Drive");
            // 2 s in INIT, longer than the first 1.6 s WaitCommand. AutoMain schedules its command group in preRun(), at
            // START, so the wait counts from START and the turret has turned to the HIVE before the preloads leave. (From
            // initialize(), SolversLib's schedule() would start the wait at once and the preloads would leave at START.)
            session.runFor(2 * SECOND);
            assertEquals(4, held(session), "the robot starts with its four preloads");
            session.startMatch();
            int heldBeforeFirstShot = -1;
            int heldAfterFirstShot = -1;
            int inCellBeforeFirstShot = -1;
            int mostInCellAfterFirstShot = 0;
            int mostHeldAfter = 0;
            int mostInCell = 0;
            int mostInCellAfterTip = 0;
            int mostHeldFromCorner = 0;
            int inCellBeforeSecondShot = -1;
            int mostHeldFromSecondFlower = 0;
            int mostInCellAfterSecondShot = 0;
            for (int tenth = 1; tenth <= 300; tenth++) {
                session.runFor(SECOND / 10);
                if (tenth % 10 == 0) {
                    report(trace(session));
                }
                if (tenth == 15) {
                    heldBeforeFirstShot = held(session);
                    inCellBeforeFirstShot = scoreCount(session, "POLLEN and NECTAR in CELL");
                    report("aim before the first shot: " + aim(session));
                }
                if (tenth > 15 && tenth <= 30) {
                    mostInCellAfterFirstShot = Math.max(mostInCellAfterFirstShot, scoreCount(session, "POLLEN and NECTAR in CELL"));
                }
                if (tenth == 30) {
                    heldAfterFirstShot = held(session);
                }
                if (tenth > 175 && tenth <= 225) {
                    mostHeldFromSecondFlower = Math.max(mostHeldFromSecondFlower, held(session));
                }
                if (tenth == 78) {
                    inCellBeforeSecondShot = scoreCount(session, "POLLEN and NECTAR in CELL");
                }
                if (tenth > 78 && tenth <= 105) {
                    mostInCellAfterSecondShot = Math.max(mostInCellAfterSecondShot, scoreCount(session, "POLLEN and NECTAR in CELL"));
                }
                if (tenth > 30 && tenth <= 80) {
                    mostHeldFromCorner = Math.max(mostHeldFromCorner, held(session));
                }
                if (tenth > 30) {
                    mostHeldAfter = Math.max(mostHeldAfter, held(session));
                }
                mostInCell = Math.max(mostInCell, scoreCount(session, "POLLEN and NECTAR in CELL"));
                if (scoreCount(session, "HIVE TIP in AUTO") > 0) {
                    mostInCellAfterTip = Math.max(mostInCellAfterTip, scoreCount(session, "POLLEN and NECTAR in CELL"));
                }
            }
            report("AutoMain: held 1.5 s into AUTO " + heldBeforeFirstShot + ", held after the first shot " + heldAfterFirstShot
                    + ", in the CELL " + inCellBeforeFirstShot + " before the first shot and " + mostInCellAfterFirstShot + " after"
                    + ", most held from the corner " + mostHeldFromCorner
                    + ", in the other CELL " + inCellBeforeSecondShot + " before the second shot and " + mostInCellAfterSecondShot + " after" + ", most held later " + mostHeldAfter + ", most held from the second FLOWER " + mostHeldFromSecondFlower
                    + ", most pieces in the CELL " + mostInCell + ", most in the other CELL after the TIP " + mostInCellAfterTip
                    + ", HIVE TIPs in AUTO " + scoreCount(session, "HIVE TIP in AUTO")
                    + ", score " + session.score());
            assertEquals(4, heldBeforeFirstShot, "the first 1.6 s WaitCommand counts from START, not from INIT");
            assertEquals(0, heldAfterFirstShot, "the first ShootCommand, 1.6 s after START, empties the magazine in its 1 s feed");
            // The code's turret offset and its one-for-one servo angles make up for each other from this spot, as on the
            // robot (docs/robots/vortex.md).
            assertTrue(mostInCellAfterFirstShot - inCellBeforeFirstShot >= 3,
                    "the preloads go into the CELL: " + inCellBeforeFirstShot + " before, " + mostInCellAfterFirstShot + " after");
            // The GARDEN's four POLLEN lie along the audience wall 4.4 inches off the path's line; the roller's vectored wheels
            // reach 5.5 inches either side.
            assertEquals(4, mostHeldFromCorner, "the path through the red corner picks up the GARDEN's four POLLEN");
            // The first shot tips the HIVE; the second and third, from the far side, go into the CELL that rises. They leave
            // while the robot still brakes into its spot (Follow ends at the path's parametric end) at the steady 640 ticks/s.
            assertTrue(mostInCellAfterTip >= 3, "the later shots go into the other CELL: " + mostInCellAfterTip);
            // The second shot, from 30 degrees off that CELL's axis, has the least room: the turret's fitted travel puts all
            // four in, as on the robot.
            assertEquals(4, mostInCellAfterSecondShot - inCellBeforeSecondShot, "the second shot puts the corner's four into the other CELL");
            // The ramp's reach is fitted so that grabflower3, which stops with the FLOWER 12.0 in ahead, takes the stack as the
            // robot does. Sliding in along the wall, its ramp still knocks the bottom POLLEN away first (docs/robots/vortex.md).
            assertTrue(mostHeldFromSecondFlower >= 3, "the second FLOWER gives its stack: " + mostHeldFromSecondFlower);
            assertEquals(1, scoreCount(session, "LEAVE"), "the robot left its spot");
            assertEquals(List.of(), session.problems());
            assertEquals(List.of(), session.unmapped());
        }
    }

    @Test
    void theAllianceAutoShootsItsPreloadsWorksTheFlowerAndDrivesItsPath() throws Exception {
        RobotProgram program = VortexFixture.program(VortexFixture.prepared());
        // AlianceAuto starts against the far wall facing the audience, about 50 inches from the far CELL of the red HIVE. That
        // CELL faces down until a partner tips the HIVE, so alone here its shots do not go in. Its first 2.5 s WaitCommand,
        // the wait for that TIP, counts from START (it schedules its command group in preRun(), see the main auto's test),
        // so after 2 s in INIT nothing leaves until 2.5 s into AUTO.
        double[] start = fieldPose(64.6807, 133.7602, 270.0);

        try (TestSessions.Handle handle = open(program, Alliance.RED, start)) {
            SimulationSession session = handle.session;
            session.armMatch("AlianceAuto", "Drive");
            session.runFor(2 * SECOND);
            assertEquals(4, held(session), "the robot starts with its four preloads");
            session.startMatch();
            int heldBeforeFirstShot = -1;
            int heldAfterFirstShot = -1;
            int mostHeldAfter = 0;
            int mostInCell = 0;
            double nearestFlower = Double.MAX_VALUE;
            for (int tenth = 1; tenth <= 300; tenth++) {
                session.runFor(SECOND / 10);
                if (tenth % 5 == 0) {
                    report(trace(session));
                }
                if (tenth == 24) {
                    heldBeforeFirstShot = held(session);
                }
                if (tenth == 45) {
                    heldAfterFirstShot = held(session);
                }
                if (tenth > 45) {
                    mostHeldAfter = Math.max(mostHeldAfter, held(session));
                }
                mostInCell = Math.max(mostInCell, scoreCount(session, "POLLEN and NECTAR in CELL"));
                BodyPose pose = session.world().bodyPose(EntityIds.CHASSIS);
                // The red-side FLOWER on the far wall, which the path goes to.
                nearestFlower = Math.min(nearestFlower, Math.hypot(pose.x() - -68.105 * INCH, pose.y() - -23.39 * INCH));
            }
            report("held 2.4 s into AUTO " + heldBeforeFirstShot + ", held after the first shot " + heldAfterFirstShot
                    + ", most held from the FLOWER " + mostHeldAfter
                    + ", most pieces in the CELL " + mostInCell
                    + ", nearest to the FLOWER " + String.format(Locale.ROOT, "%.2f m", nearestFlower) + ", score " + session.score());
            assertEquals(4, heldBeforeFirstShot, "the 2.5 s wait for the partner's TIP counts from START, not from INIT");
            assertEquals(0, heldAfterFirstShot, "the first ShootCommand empties the magazine");
            assertEquals(1, scoreCount(session, "LEAVE"), "the robot left the wall");
            assertTrue(nearestFlower < 0.40, "the path goes to the FLOWER: " + nearestFlower);
            // The ramp slides under the FLOWER's stack and the robot drives in until the balls climb it to the front roller.
            assertTrue(mostHeldAfter >= 3, "the flower arms take the FLOWER's POLLEN: " + mostHeldAfter);
            assertEquals(List.of(), session.problems());
            assertEquals(List.of(), session.unmapped());
        }
    }

    @Test
    void theTeleOpsControlsDriveTheRobotAndMoveEachMechanism() throws Exception {
        RobotProgram program = VortexFixture.program(VortexFixture.prepared());
        double[] start = fieldPose(52.87, 8.2, 90.0);

        try (TestSessions.Handle handle = open(program, Alliance.RED, start)) {
            SimulationSession session = handle.session;
            session.init("Drive");
            session.runFor(2 * SECOND);
            session.start();
            session.runFor(2 * SECOND);
            report(trace(session));

            assertEquals("true", telemetry(session, "Laser Detected"), "four preloads put one in front of the laser");
            assertTrue(jointDegrees(session, RobotJoint.COLIBRI_LEFT) > 120.0, "the flower arms start folded up");

            // Right bumper: the flower arms go down to the FLOWER position while the intake runs.
            session.setGamepad(1, bumpers(false, true));
            session.runFor(SECOND);
            double lowered = jointDegrees(session, RobotJoint.COLIBRI_LEFT);
            report("flower lowered: " + trace(session));
            assertEquals(-35.0, lowered, 3.0, "POSITION_IN lowers the ramp to the floor");
            session.setGamepad(1, GamepadState.NEUTRAL);
            session.runFor(SECOND);
            assertTrue(jointDegrees(session, RobotJoint.COLIBRI_LEFT) > 120.0, "releasing the bumper folds the arms up again");

            // Right trigger: the stopper opens and the indexer feeds the spun-up flywheel, so the preloads leave for the
            // red CELL that faces up, which the turret aims at from here within a few degrees.
            report("aim: " + aim(session));
            session.setGamepad(1, triggers(0f, 1f));
            int mostInCell = 0;
            for (int quarter = 0; quarter < 8; quarter++) {
                session.runFor(SECOND / 4);
                mostInCell = Math.max(mostInCell, scoreCount(session, "POLLEN and NECTAR in CELL"));
            }
            report("after shooting: " + trace(session));
            assertEquals(0, held(session), "the right trigger shoots everything");
            assertEquals("false", telemetry(session, "Laser Detected"), "nothing is in front of the laser once the magazine is empty");
            // Checked here: a piece the HIVE spills when it tips can roll back into the front roller afterwards.
            session.setGamepad(1, GamepadState.NEUTRAL);
            for (int quarter = 0; quarter < 12; quarter++) {
                session.runFor(SECOND / 4);
                mostInCell = Math.max(mostInCell, scoreCount(session, "POLLEN and NECTAR in CELL"));
            }
            int tips = scoreCount(session, "HIVE TIP in TELEOP");
            report("most pieces in the CELL " + mostInCell + ", HIVE TIPs in TELEOP " + tips);
            // Three NECTAR start in the CELL; two or three POLLEN more tip the HIVE, which empties the CELL again.
            assertTrue(tips >= 1 || mostInCell >= 5, "the preloads go into the CELL: most " + mostInCell + ", TIPs " + tips);

            // Left stick back drives the robot field-centrically towards the red driver, on floor the HIVE's spill does not reach
            // (along the audience wall the other way is the blue-side FLOWER, 0.59 m off centre).
            BodyPose before = session.world().bodyPose(EntityIds.CHASSIS);
            session.setGamepad(1, GamepadState.sticks(0f, 0.5f, 0f, 0f));
            session.runFor(SECOND);
            session.setGamepad(1, GamepadState.NEUTRAL);
            session.runFor(SECOND);
            BodyPose after = session.world().bodyPose(EntityIds.CHASSIS);
            report("after driving: " + trace(session));
            double towardsRed = before.y() - after.y();
            double turned = Math.toDegrees(Math.abs(Math.IEEEremainder(after.yaw() - before.yaw(), 2.0 * Math.PI)));
            assertTrue(towardsRed > 0.3, "a second of half stick drives the robot towards the red wall: " + towardsRed + " m");
            assertTrue(turned < 5.0, "driving field-centrically does not turn the robot: " + turned + " degrees");
            assertEquals(List.of(), session.problems());
            assertEquals(List.of(), session.unmapped());
        }
    }
}

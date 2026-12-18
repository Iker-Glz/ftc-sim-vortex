package dev.ftcsim.simulator;

import dev.ftcsim.contracts.world.BodyPose;
import dev.ftcsim.contracts.world.BodyView;
import dev.ftcsim.contracts.world.RayView;
import dev.ftcsim.contracts.world.Vec3;
import dev.ftcsim.hardware.device.StepListener;
import dev.ftcsim.hardware.lynx.DigitalInput;
import dev.ftcsim.simulator.robot.RobotSpec;

/**
 * A {@link RobotSpec.DigitalSensor} on its hub's digital pin: after each physics step it looks along its ray from where it
 * sits on the chassis, and the pin reads the sensor's detected level until the next step if a surface was within its
 * range. Before the first step nothing is detected.
 */
final class BeamSwitch implements DigitalInput, StepListener {

    private final RobotSpec.DigitalSensor sensor;
    private final BodyView chassis;
    private final RayView rays;
    private final Vec3 position;
    private final Vec3 direction;
    private volatile boolean detected;

    BeamSwitch(RobotSpec.DigitalSensor sensor, BodyView chassis, RayView rays) {
        this.sensor = sensor;
        this.chassis = chassis;
        this.rays = rays;
        this.position = new Vec3(sensor.x(), sensor.y(), sensor.z());
        double azimuth = Math.toRadians(sensor.azimuthDegrees());
        this.direction = new Vec3(StrictMath.cos(azimuth), StrictMath.sin(azimuth), 0.0);
    }

    @Override
    public void afterStep(long stepNanos) {
        BodyPose pose = chassis.sample();
        detected = rays.cast(pose.pointToField(position), pose.directionToField(direction), sensor.rangeM()) != null;
    }

    @Override
    public boolean level(long nowNanos) {
        return detected == sensor.detectedHigh();
    }

    /** Whether the last look found a surface within range. */
    boolean detected() {
        return detected;
    }
}

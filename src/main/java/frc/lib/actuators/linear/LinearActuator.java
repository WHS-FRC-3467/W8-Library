// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.actuators.linear;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import frc.lib.actuators.Actuator;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.ControlType;
import java.util.Optional;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/**
 * Abstract class for linear mechanisms, which are mechanisms that move in a straight line. This
 * class extends Actuator and provides characteristics specific to linear mechanisms. Supports
 * mechanisms at any orientation angle, including dynamic angle updates for pivoting mechanisms.
 */
public abstract class LinearActuator<T extends MotorIO> extends Actuator<T> {

    /**
     * Characteristics for a linear mechanism.
     *
     * @param minDistance Minimum extension distance
     * @param maxDistance Maximum extension distance
     * @param startingDistance Starting extension distance
     * @param drumRadius The radius of the drum causing linear motion
     * @param orientation The 3D orientation of the linear mechanism's axis of motion. The mechanism
     *     extends along the positive X-axis in its local frame, then rotated by this orientation.
     *     Uses WPILib's counter-clockwise positive convention around Y-axis:
     *     <ul>
     *       <li>Pitch of 0° = horizontal mechanism extending forward
     *       <li>Pitch of -90° (-π/2 radians) = vertical mechanism extending upward (elevator)
     *       <li>Pitch of 90° (π/2 radians) = vertical mechanism extending downward
     *     </ul>
     */
    public record LinearMechCharacteristics(
            Distance minDistance,
            Distance maxDistance,
            Distance startingDistance,
            Distance drumRadius,
            Rotation3d orientation) {}

    private final double drumRadiusMeters;
    private final LinearActuatorVisualizer visualizer;

    public LinearActuator(String name, LinearMechCharacteristics characteristics, T io) {
        super(name, io);
        visualizer = new LinearActuatorVisualizer(name, characteristics);
        drumRadiusMeters = characteristics.drumRadius().in(Meters);
    }

    protected Distance toDistance(Angle angle) {
        return Meters.of(angle.in(Radians) * drumRadiusMeters);
    }

    protected Angle toAngle(Distance distance) {
        return Radians.of(distance.in(Meters) / drumRadiusMeters);
    }

    private Optional<Distance> getTrajectoryDistance() {
        if (inputs.controlType != ControlType.POSITION || inputs.positionError == null) {
            return Optional.empty();
        }

        return Optional.of(toDistance(inputs.activeTrajectoryPosition));
    }

    private Optional<Distance> getGoalDistance() {
        if (inputs.controlType != ControlType.POSITION || inputs.positionError == null) {
            return Optional.empty();
        }

        return Optional.of(toDistance(inputs.goalPosition));
    }

    /**
     * Gets the current goal linear position of the mechanism, as set by the last position control
     * request. Returns 0 m if not in position control mode.
     *
     * @return Goal linear position
     */
    public Distance getGoalLinearPosition() {
        return getGoalDistance().orElse(Meters.zero());
    }

    // Checks if mechanism is near a goal position within a specified tolerance
    public boolean nearGoal(Distance goalPosition, Distance tolerance) {
        return MathUtil.isNear(
                toDistance(getPosition()).in(BaseUnits.DistanceUnit),
                goalPosition.in(BaseUnits.DistanceUnit),
                tolerance.in(BaseUnits.DistanceUnit));
    }

    /**
     * Sets the motor's internal encoder to interpret the current mechanism position as "position".
     * For example, if you call MotorIOTalonFX.setEncoderPosition(Rotations.of(0.0)), the motor's
     * internal encoder will read the current mechanism position as zero.
     *
     * @param position The new encoder reading for the current mechanism position.
     */
    public void setEncoderPosition(Distance position) {
        io.setEncoderPosition(Radians.of(position.in(Meters) / drumRadiusMeters));
    }

    @Override
    public void periodic() {
        super.periodic();

        visualizer.setMeasuredDistance(toDistance(inputs.position));
        visualizer.setTrajectoryDistance(getTrajectoryDistance());
        visualizer.setGoalDistance(getGoalDistance());
    }

    /**
     * Updates the orientation of the linear mechanism. This is useful for pivoting linear
     * mechanisms where the angle changes dynamically.
     *
     * @param orientation The new orientation of the mechanism
     */
    public void setOrientation(Rotation3d orientation) {
        visualizer.setOrientation(orientation);
    }

    /**
     * Gets the current orientation of the linear mechanism.
     *
     * @return The current orientation
     */
    public Rotation3d getOrientation() {
        return visualizer.getOrientation();
    }
}

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.actuators.linear;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import frc.lib.actuators.Actuator;
import frc.lib.io.motor.MotorIO;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/**
 * Abstract class for linear mechanisms, which are mechanisms that move in a straight line. This
 * class extends Actuator and provides characteristics specific to linear mechanisms. Supports
 * mechanisms at any orientation angle, including dynamic angle updates for pivoting mechanisms.
 *
 * @param <ConfigType> the type which holds the MotorIO implementation's config
 */
public abstract class LinearActuator<ConfigType> extends Actuator<ConfigType> {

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

    public LinearActuator(String name, LinearMechCharacteristics characteristics, MotorIO<ConfigType> io) {
        super(name, io);
        drumRadiusMeters = characteristics.drumRadius().in(Meters);
    }

    protected Distance toDistance(Angle angle) {
        return Meters.of(angle.in(Radians) * drumRadiusMeters);
    }

    protected Angle toAngle(Distance distance) {
        return Radians.of(distance.in(Meters) / drumRadiusMeters);
    }

    // Checks if mechanism is near a goal position within a specified tolerance
    public boolean nearGoal(Distance goalPosition, Distance tolerance) {
        return MathUtil.isNear(
                toDistance(getPosition()).in(BaseUnits.DistanceUnit),
                goalPosition.in(BaseUnits.DistanceUnit),
                tolerance.in(BaseUnits.DistanceUnit));
    }

    @Override
    public void periodic() {
        super.periodic();
    }
}

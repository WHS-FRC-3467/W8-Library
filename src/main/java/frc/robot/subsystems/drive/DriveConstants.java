/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.lib.actuators.SimFriction;
import frc.lib.io.gyro.GyroIO;
import frc.lib.io.gyro.GyroIOPigeon2;
import frc.lib.swerve.ModuleFactory;
import frc.lib.swerve.PhoenixOdometryThread;
import frc.lib.util.Device;
import frc.lib.util.PID;
import frc.robot.Constants;
import frc.robot.generated.TunerConstants;
import java.util.Optional;
import java.util.concurrent.locks.ReentrantLock;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;

/**
 * Everything about the drivetrain that is not in the Tuner-generated {@link TunerConstants}:
 * project-specific constants, and {@link #get()}, which builds the {@link Drive} for the current
 * robot mode.
 *
 * <p>{@link TunerConstants} should stay exactly as Tuner X generates it, so it can be replaced
 * wholesale when the swerve project is regenerated. Anything that would otherwise be edited into
 * it belongs here.
 */
public class DriveConstants {
    /**
     * Maximum absolute pitch/roll angle at which the drivetrain is still considered level. When the
     * robot's pitch/roll exceeds this threshold, the drivetrain is treated as angled and
     * vision-based pose updates are ignored to prevent inaccurate pose estimation while the robot
     * is on an incline or bump.
     */
    public static final Angle ANGLED_TOLERANCE = Degrees.of(3.0);

    public static final Distance ALLOWABLE_PATH_ERROR = Inches.of(18.0);
    public static final Distance ALLOWABLE_SHOT_POSE_ERROR = Inches.of(18.0);

    /** How fast the odometry thread samples: 250 Hz on CAN FD, 100 Hz otherwise. */
    public static final double ODOMETRY_FREQUENCY = TunerConstants.kCANBus.isNetworkFD() ? 250.0 : 100.0;

    /** Applied to the Pigeon 2 on top of the generated constants, which leave its config unset. */
    public static final Pigeon2Configuration PIGEON_CONFIGURATION =
            new Pigeon2Configuration().withMountPose(new MountPoseConfigs().withMountPoseRoll(Degrees.of(180.0)));

    // Used only to work out the simulated drive inertia
    private static final Mass WHEEL_MASS = Kilograms.of(0.25);

    private DriveConstants() {}

    /**
     * Creates and returns a Drive subsystem configured for the current robot mode.
     *
     * @return Drive subsystem instance with appropriate IO implementations
     */
    public static Drive get() {
        // The generated steer config limits the stator current; the sim applies the same limit
        // to the steer motors' torque current.
        var steerCurrentLimit =
                Amps.of(TunerConstants.FrontLeft.SteerMotorInitialConfigs.CurrentLimits.StatorCurrentLimit);

        ModuleFactory modules = new ModuleFactory(
                TunerConstants.kCANBus.getName(),
                new PID(SlotConfigs.from(TunerConstants.FrontLeft.DriveMotorGains)),
                new PID(SlotConfigs.from(TunerConstants.FrontLeft.SteerMotorGains)),
                steerCurrentLimit,
                calculateDriveOutputInertia(),
                SimFriction.coulomb(calculateDriveStaticFrictionVoltage()),
                SimFriction.coulomb(calculateSteerStaticFrictionVoltage()));

        return switch (Constants.CURRENT_MODE) {
            case REAL -> {
                PhoenixOdometryThread thread = new PhoenixOdometryThread(
                        TunerConstants.kCANBus.isNetworkFD(), ODOMETRY_FREQUENCY, new ReentrantLock());
                Device.CAN pigeon =
                        new Device.CAN(TunerConstants.DrivetrainConstants.Pigeon2Id, TunerConstants.kCANBus.getName());
                yield new Drive(
                        new GyroIOPigeon2(pigeon, PIGEON_CONFIGURATION, thread),
                        Optional.of(thread),
                        modules.real("FrontLeft", TunerConstants.FrontLeft, thread),
                        modules.real("FrontRight", TunerConstants.FrontRight, thread),
                        modules.real("BackLeft", TunerConstants.BackLeft, thread),
                        modules.real("BackRight", TunerConstants.BackRight, thread));
            }
            case SIM ->
                new Drive(
                        new GyroIO() {},
                        Optional.empty(),
                        modules.sim("FrontLeft", TunerConstants.FrontLeft),
                        modules.sim("FrontRight", TunerConstants.FrontRight),
                        modules.sim("BackLeft", TunerConstants.BackLeft),
                        modules.sim("BackRight", TunerConstants.BackRight));
            case REPLAY ->
                new Drive(
                        new GyroIO() {},
                        Optional.empty(),
                        modules.replay("FrontLeft", TunerConstants.FrontLeft),
                        modules.replay("FrontRight", TunerConstants.FrontRight),
                        modules.replay("BackLeft", TunerConstants.BackLeft),
                        modules.replay("BackRight", TunerConstants.BackRight));
            default -> throw new IllegalStateException("Unrecognized Robot Mode");
        };
    }

    /**
     * Returns the approximate output-side inertia seen by one drive motor at the wheel shaft.
     *
     * <p>This includes the wheel's own spin inertia plus the equivalent rotational inertia needed
     * to accelerate one quarter of the robot mass through the wheel radius:
     *
     * <pre>
     * a = alpha * r
     * F = m_eff * a
     * tau = F * r
     * tau = m_eff * r^2 * alpha
     * J_equiv = m_eff * r^2 ~ reflected translational inertia onto the wheel
     * </pre>
     */
    private static MomentOfInertia calculateDriveOutputInertia() {
        double wheelRadiusMeters = TunerConstants.FrontLeft.WheelRadius; // meters
        // MOI of solid center-driven wheel
        MomentOfInertia wheelInertia =
                KilogramSquareMeters.of(0.5 * WHEEL_MASS.in(Kilograms) * Math.pow(wheelRadiusMeters, 2));
        // Equivalent MOI of robot mass seen at wheel shaft (1/4 of robot mass per wheel)
        MomentOfInertia robotInertia =
                KilogramSquareMeters.of(Constants.FULL_ROBOT_MASS.in(Kilograms) / 4.0 * Math.pow(wheelRadiusMeters, 2));
        // MOIs referencing same axis of rotation are additive
        return wheelInertia.plus(robotInertia);
    }

    private static double calculateDriveStaticFrictionVoltage() {
        double kS =         TunerConstants.FrontLeft.DriveMotorGains.kS;

        if (TunerConstants.FrontLeft.DriveMotorClosedLoopOutput == ClosedLoopOutputType.Voltage) {
            return kS;
        }

        double R = DCMotor.getKrakenX60(1).R;

        return kS * R;
    }

    private static double calculateSteerStaticFrictionVoltage() {
                double kS =         TunerConstants.FrontLeft.SteerMotorGains.kS;

        if (TunerConstants.FrontLeft.SteerMotorClosedLoopOutput == ClosedLoopOutputType.Voltage) {
            return kS;
        }

        double R = DCMotor.getKrakenX44(1).R;

        return kS * R;
    }
}

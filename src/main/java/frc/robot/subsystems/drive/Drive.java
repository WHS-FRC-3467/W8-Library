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

import static org.wpilib.units.Units.*;

import frc.lib.io.gyro.GyroIO;
import frc.lib.io.gyro.GyroIOInputsAutoLogged;
import frc.lib.posestimator.SwerveOdometry.OdometryObservation;
import frc.lib.swerve.Module;
import frc.lib.swerve.PhoenixOdometryThread;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.PowerProfiler;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.GlobalPoseEstimator;
import frc.robot.generated.TunerConstants;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

public class Drive implements Mechanism, AutoCloseable {
    public final GlobalPoseEstimator globalPoseEstimator = GlobalPoseEstimator.getInstance();

    public static final double DRIVE_BASE_RADIUS = Math.max(
            Math.max(
                    Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
                    Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
            Math.max(
                    Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
                    Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

    public static final List<Translation2d> MODULE_TRANSLATIONS = List.of(
            new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
            new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
            new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
            new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY));

    private static final LoggedTunableNumber AUTO_TRANSLATION_KP =
            new LoggedTunableNumber("Drive/AutoTranslationPID/kP", 6.0);
    private static final LoggedTunableNumber AUTO_TRANSLATION_KI =
            new LoggedTunableNumber("Drive/AutoTranslationPID/kI", 0.0);
    private static final LoggedTunableNumber AUTO_TRANSLATION_KD =
            new LoggedTunableNumber("Drive/AutoTranslationPID/kD", 0.0);
    private static final LoggedTunableNumber AUTO_THETA_KP = new LoggedTunableNumber("Drive/AutoThetaPID/kP", 8.0);
    private static final LoggedTunableNumber AUTO_THETA_KI = new LoggedTunableNumber("Drive/AutoThetaPID/kI", 0.0);
    private static final LoggedTunableNumber AUTO_THETA_KD = new LoggedTunableNumber("Drive/AutoThetaPID/kD", 0.1);

    private static final double loop_period_seconds = Constants.LOOP_PERIOD.in(Seconds);

    // Held while reading anything the odometry thread fills. Unused in sim and replay, which have
    // no thread.
    private final Lock odometryLock;

    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();

    private final Module[] modules = new Module[4]; // FL, FR, BL, BR

    private final Alert gyroDisconnectedAlert =
            new Alert("drivetrain_gyro_disconnect", "Disconnected gyro, using kinematics as fallback.", Level.HIGH);

    private SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(MODULE_TRANSLATIONS.toArray(Translation2d[]::new));

    private final PIDController autoXController =
            new PIDController(AUTO_TRANSLATION_KP.get(), AUTO_TRANSLATION_KI.get(), AUTO_TRANSLATION_KD.get());
    private final PIDController autoYController =
            new PIDController(AUTO_TRANSLATION_KP.get(), AUTO_TRANSLATION_KI.get(), AUTO_TRANSLATION_KD.get());
    private final PIDController autoThetaController =
            new PIDController(AUTO_THETA_KP.get(), AUTO_THETA_KI.get(), AUTO_THETA_KD.get());

    /**
     * Constructs a new Drive subsystem.
     *
     * @param gyroIO IO interface for the gyro
     * @param odometryThread the thread filling the modules' and gyro's odometry queues, if there
     *     is one. It is started here, so everything must already be registered with it
     * @param flModule the front left module
     * @param frModule the front right module
     * @param blModule the back left module
     * @param brModule the back right module
     */
    public Drive(
            GyroIO gyroIO,
            Optional<PhoenixOdometryThread> odometryThread,
            Module flModule,
            Module frModule,
            Module blModule,
            Module brModule) {
        this.gyroIO = gyroIO;
        this.odometryLock =
                odometryThread.map(PhoenixOdometryThread::getOdometryLock).orElseGet(ReentrantLock::new);

        modules[0] = flModule;
        modules[1] = frModule;
        modules[2] = blModule;
        modules[3] = brModule;

        // Start odometry thread
        odometryThread.ifPresent(Thread::start);

        autoThetaController.enableContinuousInput(-Math.PI, Math.PI);

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    @SuppressWarnings("LockNotBeforeTry")
    public void periodic() {
        odometryLock.lock(); // Prevents odometry updates while reading data
        gyroIO.updateInputs(gyroInputs);
        Logger.processInputs("Drive/Gyro", gyroInputs);
        for (var module : modules) {
            module.periodic();
        }
        odometryLock.unlock();

        // Stop moving when disabled
        if (RobotState.isDisabled()) {
            for (var module : modules) {
                module.stop();
            }
        }

        // Log empty setpoint states when disabled
        if (RobotState.isDisabled()) {
            Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
            Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
        }

        LoggedTunableNumber.ifChanged(
                hashCode(),
                () -> {
                    autoXController.setPID(
                            AUTO_TRANSLATION_KP.get(), AUTO_TRANSLATION_KI.get(), AUTO_TRANSLATION_KD.get());
                    autoYController.setPID(
                            AUTO_TRANSLATION_KP.get(), AUTO_TRANSLATION_KI.get(), AUTO_TRANSLATION_KD.get());
                },
                AUTO_TRANSLATION_KP,
                AUTO_TRANSLATION_KI,
                AUTO_TRANSLATION_KD);

        LoggedTunableNumber.ifChanged(
                hashCode(),
                () -> autoThetaController.setPID(AUTO_THETA_KP.get(), AUTO_THETA_KI.get(), AUTO_THETA_KD.get()),
                AUTO_THETA_KP,
                AUTO_THETA_KI,
                AUTO_THETA_KD);

        // Update gyro alert
        gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.CURRENT_MODE != Mode.SIM);

        double[] sampleTimestamps = modules[0].getOdometryTimestamps();
        int sampleCount = sampleTimestamps.length;

        for (int sampleIndex = 0; sampleIndex < sampleCount; sampleIndex++) {
            SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
            for (int i = 0; i < 4; i++) {
                modulePositions[i] = modules[i].getOdometryPositions()[sampleIndex];
            }

            Optional<Rotation2d> gyroAngle = Optional.empty();
            if (gyroInputs.connected) {
                gyroAngle = Optional.of(gyroInputs.yawPosition);
            }

            globalPoseEstimator.addOdometryObservation(new OdometryObservation(
                    Seconds.of(sampleTimestamps[sampleIndex]), modulePositions, gyroAngle, new boolean[] {
                        false, false, false, false
                    }));
        }

        // Update RobotState velocity
        globalPoseEstimator.setRobotRelativeVelocity(getChassisVelocities());

        Logger.recordOutput(
                "Drive/Speed", new Translation2d(getChassisVelocities().vx, getChassisVelocities().vy).getNorm() * -1);
    }

    /**
     * Runs the drive at the desired velocity.
     *
     * @param speeds Speeds in meters/sec
     */
    public void runVelocity(ChassisVelocities speeds) {
        // Calculate module setpoints
        ChassisVelocities discreteSpeeds = speeds.discretize(loop_period_seconds);
        SwerveModuleVelocity[] setpointStates = kinematics.toSwerveModuleVelocities(discreteSpeeds);
        setpointStates =
                SwerveDriveKinematics.desaturateWheelVelocities(setpointStates, TunerConstants.kSpeedAt12Volts);

        // Log unoptimized setpoints and setpoint speeds
        Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
        Logger.recordOutput("SwerveChassisVelocities/Setpoints", discreteSpeeds);

        // Send setpoints to modules
        for (int i = 0; i < 4; i++) {
            setpointStates[i] = modules[i].runSetpoint(setpointStates[i]);
        }

        // Log optimized setpoints returned by each module
        Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
    }

    /**
     * Runs the drive in a straight line with the specified drive output.
     *
     * @param output Drive output voltage (-12 to 12)
     */
    public void runCharacterization(double output) {
        for (int i = 0; i < 4; i++) {
            modules[i].runCharacterization(output);
        }
    }

    /** Stops the drive. */
    public void stop() {
        runVelocity(new ChassisVelocities());
    }

    /** Resets the internal PID state used for trajectory following. */
    public void resetTrajectoryControllers() {
        autoXController.reset();
        autoYController.reset();
        autoThetaController.reset();
    }

    /**
     * Stops the drive and turns the modules to an X arrangement to resist movement. The modules
     * will return to their normal orientations the next time a nonzero velocity is requested.
     */
    public void stopWithX() {
        Rotation2d[] headings = new Rotation2d[4];
        for (int i = 0; i < 4; i++) {
            // SAFETY: We define MODULE_TRANSLATIONS to be nonzero
            headings[i] = MODULE_TRANSLATIONS.get(i).getAngle().get();
        }
        kinematics.resetHeadings(headings);
        stop();
    }

    /** Returns the module states (turn angles and drive velocities) for all of the modules. */
    @AutoLogOutput(key = "SwerveStates/Measured")
    private SwerveModuleVelocity[] getModuleStates() {
        SwerveModuleVelocity[] states = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            states[i] = modules[i].getState();
        }
        return states;
    }

    /**
     * Returns the module positions (turn angles and drive positions) for all of the modules.
     *
     * @return Array of module positions for all four modules
     */
    protected SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] states = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            states[i] = modules[i].getPosition();
        }
        return states;
    }

    /**
     * Returns the measured chassis speeds of the robot.
     *
     * @return Current chassis speeds in meters per second and radians per second
     */
    @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
    public ChassisVelocities getChassisVelocities() {
        return kinematics.toChassisVelocities(getModuleStates());
    }

    /**
     * Returns the position of each module in radians.
     *
     * @return Array of drive positions in radians for all four modules
     */
    public double[] getWheelRadiusCharacterizationPositions() {
        double[] values = new double[4];
        for (int i = 0; i < 4; i++) {
            values[i] = modules[i].getWheelRadiusCharacterizationPosition();
        }
        return values;
    }

    /**
     * Returns the average velocity of the modules in rotations/sec (Phoenix native units).
     *
     * @return Average drive velocity in rotations per second
     */
    public double getFFCharacterizationVelocity() {
        double output = 0.0;
        for (int i = 0; i < 4; i++) {
            output += modules[i].getFFCharacterizationVelocity() / 4.0;
        }
        return output;
    }

    /**
     * Returns the maximum linear speed in meters per sec.
     *
     * @return Maximum linear speed in meters per second
     */
    public double getMaxLinearSpeedMetersPerSec() {
        return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    }

    /**
     * Returns the maximum angular speed in radians per sec.
     *
     * @return Maximum angular speed in radians per second
     */
    public double getMaxAngularSpeedRadPerSec() {
        return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
    }

    /**
     * Returns the acceleration of the gyro in the X direction.
     *
     * @return Acceleration in the X direction
     */
    public LinearAcceleration getAccelerationX() {
        return gyroInputs.xAcceleration;
    }

    /**
     * Returns the acceleration of the gyro in the Y direction.
     *
     * @return Acceleration in the Y
     */
    public LinearAcceleration getAccelerationY() {
        return gyroInputs.yAcceleration;
    }

    /**
     * Returns whether the drivetrain is operating at a significant angle.
     *
     * <p>This checks the current pitch and roll reported by the gyro against the configured maximum
     * allowed angle ({@link DriveConstants#ANGLED_TOLERANCE}). It is used to detect when the robot
     * is on an incline or traversing a bump so that vision-based pose updates can be temporarily
     * ignored while the drivetrain is not level.
     *
     * @return {@code true} if the absolute pitch or roll exceeds the allowed threshold, indicating
     *     the drivetrain is sufficiently angled; {@code false} otherwise.
     */
    public boolean isAngled() {
        if (RobotBase.isSimulation()) {
            return false;
        }

        double pitch = MathUtil.inputModulus(gyroInputs.pitchPosition.getDegrees(), -180.0, 180.0);
        double roll = MathUtil.inputModulus(gyroInputs.rollPosition.getDegrees(), -180.0, 180.0);
        double tolerance = DriveConstants.ANGLED_TOLERANCE.in(Degrees);

        return Math.abs(pitch) > tolerance || Math.abs(roll) > tolerance;
    }

    public Rotation2d getRawGyroAngle() {
        return gyroInputs.yawPosition;
    }

    /**
     * Registers the module's drive and turn current and voltage to the power profiler.
     *
     * @param powerProfiler The power profiler to register the module's current and voltage to
     */
    public void registerModules(PowerProfiler powerProfiler) {
        for (int i = 0; i < modules.length; i++) {
            // FL, FR, BL, BR
            String moduleName = modules[i].getName();
            modules[i].registerModules("DriveBase/" + moduleName, powerProfiler);
        }
    }

    @Override
    public void close() {
        for (Module module : modules) {
            module.close();
        }
    }
}

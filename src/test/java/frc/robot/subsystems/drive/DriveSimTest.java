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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;

import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import frc.robot.GlobalPoseEstimator;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.DriveToPose;
import frc.robot.commands.autos.AutoConstants;
import frc.robot.commands.autos.AutoUtil;
import frc.robot.commands.autos.Example;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.simulation.DriverStationSim;

/** Runs the drive's actuator-based modules against the simulated motors. */
class DriveSimTest {
    private static final long LOOP_PERIOD_MS = 20;

    private static final Scheduler scheduler = Scheduler.getDefault();

    private static Drive drive;

    @BeforeAll
    static void setUp() {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        drive = DriveConstants.get();
    }

    @AfterAll
    static void tearDown() {
        scheduler.cancelAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        drive.close();
    }

    /** Commands the velocity every loop for the given time, in real time (the sims follow the clock). */
    private static void drive(ChassisVelocities velocities, int loops) throws InterruptedException {
        for (int i = 0; i < loops; i++) {
            drive.runVelocity(velocities);
            scheduler.run();
            Thread.sleep(LOOP_PERIOD_MS);
        }
    }

    @Test
    void wheelsReachCommandedSpeedAndSteerFollowsTheSetpoint() throws InterruptedException {
        // Straight ahead: every wheel should settle near the commanded speed, pointing forward.
        drive(new ChassisVelocities(1.5, 0.0, 0.0), 100);
        assertEquals(1.5, drive.getChassisVelocities().vx, 0.3, "chassis never reached the commanded speed");
        for (SwerveModulePosition position : drive.getModulePositions()) {
            assertEquals(0.0, position.angle.getDegrees(), 10.0, "module not pointing forward");
            assertTrue(position.distance > 0.5, "wheel never moved");
        }

        // Diagonal: the steer motors (position control) should turn every module to 60 degrees.
        // (Not 90: that is the optimizer's flip boundary, where it may pick -90 and reverse.)
        drive(new ChassisVelocities(0.75, 1.3, 0.0), 150);
        for (SwerveModulePosition position : drive.getModulePositions()) {
            assertEquals(60.0, position.angle.getDegrees(), 10.0, "module not pointing diagonally");
        }
    }

    @Test
    void driveToPoseReachesTheTargetAndStops() throws InterruptedException {
        DriveToPoseConfig config = DriveToPoseConfig.builder()
                .linearTolerance(Meters.of(0.1))
                .angularTolerance(Degrees.of(5.0))
                .maxLinearVelocity(MetersPerSecond.of(2.0))
                .maxAngularVelocity(RadiansPerSecond.of(2.0 * Math.PI))
                .maxLinearAcceleration(MetersPerSecondPerSecond.of(3.0))
                .maxAngularAcceleration(RadiansPerSecondPerSecond.of(4.0 * Math.PI))
                .build();
        GlobalPoseEstimator estimator = GlobalPoseEstimator.getInstance();

        // Let the drive settle from whatever ran before, then start from a known pose
        drive(new ChassisVelocities(), 25);
        estimator.resetPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO));
        Pose2d target = new Pose2d(2.5, 2.0, new Rotation2d(Math.PI / 2.0));

        // A diagonal move with a quarter turn, so both the linear and the heading controller work
        Command command = new DriveToPose(drive, config).driveToPose(target);
        scheduler.schedule(command);
        for (int i = 0; i < 400 && scheduler.isScheduledOrRunning(command); i++) {
            scheduler.run();
            Thread.sleep(LOOP_PERIOD_MS);
        }

        assertFalse(scheduler.isScheduledOrRunning(command), "command never finished");
        Pose2d pose = estimator.getEstimatedPose();
        assertEquals(0.0, pose.getTranslation().getDistance(target.getTranslation()), 0.15, "did not reach the target");
        assertEquals(90.0, pose.getRotation().getDegrees(), 8.0, "did not turn to the target heading");

        // The command stops the drive when it finishes
        for (int i = 0; i < 25; i++) {
            scheduler.run();
            Thread.sleep(LOOP_PERIOD_MS);
        }
        assertEquals(0.0, Math.hypot(drive.getChassisVelocities().vx, drive.getChassisVelocities().vy), 0.1);
    }

    @Test
    void exampleAutoDrivesToItsLastPose() throws InterruptedException {
        GlobalPoseEstimator estimator = GlobalPoseEstimator.getInstance();
        Example auto = new Example("ExampleLeft", false);
        // The example auto only uses the drive-to-pose controller from its context
        AutoUtil.AutoCtx ctx = new AutoUtil.AutoCtx(
                drive, null, null, null, null, new DriveToPose(drive, AutoConstants.DEFAULT_DRIVE_TO_POSE_CONFIG));

        drive(new ChassisVelocities(), 25);
        estimator.resetPose(auto.getPoses().first());
        Pose2d last = auto.getPoses().get(auto.getPoses().size() - 1);

        Command command = auto.create(ctx);
        scheduler.schedule(command);
        for (int i = 0; i < 500 && scheduler.isScheduledOrRunning(command); i++) {
            scheduler.run();
            Thread.sleep(LOOP_PERIOD_MS);
        }

        assertFalse(scheduler.isScheduledOrRunning(command), "auto never finished");
        // The last leg of the example uses a 1 m linear tolerance
        assertEquals(
                0.0,
                estimator.getEstimatedPose().getTranslation().getDistance(last.getTranslation()),
                1.1,
                "auto did not end near its last pose");
    }

    /** Holds the stick forward for a second and returns how far the robot moved along the field's X axis. */
    private static double driveForwardAs(AllianceStationID station) throws InterruptedException {
        GlobalPoseEstimator estimator = GlobalPoseEstimator.getInstance();
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
        drive(new ChassisVelocities(), 25);
        estimator.resetPose(Pose2d.ZERO);

        Command command = DriveCommands.joystickDrive(drive, () -> 0.5, () -> 0.0, () -> 0.0);
        scheduler.schedule(command);
        for (int i = 0; i < 50; i++) {
            scheduler.run();
            Thread.sleep(LOOP_PERIOD_MS);
        }
        scheduler.cancel(command);
        return estimator.getEstimatedPose().getX();
    }

    @Test
    void pushingForwardDrivesAwayFromTheDriver() throws InterruptedException {
        // The field's +X axis points from the red wall to the blue wall
        assertTrue(driveForwardAs(AllianceStationID.RED_1) > 0.2, "red should drive toward blue");
        assertTrue(driveForwardAs(AllianceStationID.BLUE_1) < -0.2, "blue should drive toward red");
        DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
        DriverStationSim.notifyNewData();
    }
}

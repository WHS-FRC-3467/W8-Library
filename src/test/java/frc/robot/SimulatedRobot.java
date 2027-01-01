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

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.physics.PhysicsWorld;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerConstants;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.intake.IntakeSuperstructureConstants;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructureConstants;
import frc.robot.subsystems.tower.Tower;
import frc.robot.subsystems.tower.TowerConstants;
import java.nio.file.Path;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

/**
 * The real subsystems, enabled and running in the physics simulation, for tests. Runs as fast as the
 * computer can, and gives the same result every time.
 */
class SimulatedRobot implements AutoCloseable {
    static final double LOOP_SECONDS = 0.02;

    /** Returns the field coordinate that is this far from red's wall. */
    static double x(double metersFromRedWall) {
        return FieldConstants.ALLIANCE_WALL_X + metersFromRedWall;
    }

    /** Returns the field coordinate that is this far from the field's right edge, as red's drivers see it. */
    static double y(double metersFromRightEdge) {
        return FieldConstants.RIGHT_EDGE_Y + metersFromRightEdge;
    }

    private final Scheduler scheduler = Scheduler.getDefault();

    final PhysicsSim sim;
    final PhysicsWorld world;
    final Drive drive;
    final Indexer indexer;
    final IntakeSuperstructure intake;
    final ShooterSuperstructure shooter;
    final Tower tower;

    /** What the drive is told to do, relative to the robot. */
    ChassisVelocities velocity = new ChassisVelocities();

    /** A robot on the real field. */
    SimulatedRobot() {
        this(() -> PhysicsSim.createIfRequested().orElseThrow());
    }

    /** A robot in another world, such as an empty one. */
    SimulatedRobot(Path model) {
        this(() -> new PhysicsSim(Path.of(System.getProperty(PhysicsSim.LIBRARY_PROPERTY)), model));
    }

    private SimulatedRobot(Supplier<PhysicsSim> createSim) {
        assertTrue(HAL.initialize());
        PhysicsWorld.stopClock();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        sim = createSim.get();
        world = sim.getWorld();
        drive = DriveConstants.get();
        indexer = IndexerConstants.get();
        intake = IntakeSuperstructureConstants.get();
        shooter = ShooterSuperstructureConstants.get();
        tower = TowerConstants.get();
        GlobalPoseEstimator.getInstance().resetPose(PhysicsSim.CLEAR_PLACE);
        sim.startStepped(PhysicsSim.CLEAR_PLACE);
    }

    @Override
    public void close() {
        scheduler.cancelAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        drive.close();
        indexer.close();
        intake.close();
        shooter.close();
        tower.close();
        sim.close();
        PhysicsWorld.restartClock();
    }

    void stopEverything() {
        scheduler.cancelAll();
        velocity = new ChassisVelocities();
    }

    void schedule(Command... commands) {
        for (Command command : commands) {
            scheduler.schedule(command);
        }
    }

    /** Puts the robot somewhere, as at the start of an auto, and lets it settle. */
    void startAt(double x, double y, double degrees) {
        Pose2d pose = new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
        GlobalPoseEstimator.getInstance().resetPose(pose);
        world.setRobotPose(pose);
        run(0.3);
    }

    void run(double seconds) {
        runUntil(() -> false, seconds);
    }

    /** Runs the robot loop until something happens. Returns whether it did. */
    boolean runUntil(BooleanSupplier done, double timeoutSeconds) {
        for (int i = 0; i < Math.round(timeoutSeconds / LOOP_SECONDS); i++) {
            drive.runVelocity(velocity);
            scheduler.run();
            if (done.getAsBoolean()) {
                return true;
            }
            world.advance(LOOP_SECONDS);
        }
        return false;
    }

    /** Changes speed over half a second, gently enough that the wheels don't slip. */
    void rampTo(double x, double y, double omega) {
        ChassisVelocities from = velocity;
        for (double t = 0.0; t <= 1.0; t += LOOP_SECONDS / 0.5) {
            velocity = new ChassisVelocities(
                    from.vx + (x - from.vx) * t, from.vy + (y - from.vy) * t, from.omega + (omega - from.omega) * t);
            run(LOOP_SECONDS);
        }
        velocity = new ChassisVelocities(x, y, omega);
    }
}

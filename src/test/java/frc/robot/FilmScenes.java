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

import static frc.robot.SimulatedRobot.x;
import static frc.robot.SimulatedRobot.y;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RotationsPerSecond;

import frc.lib.physics.PhysicsRecorder;
import java.nio.file.Path;
import java.util.Map;
import java.util.TreeSet;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Ready-made things for the robot to do on film, e.g. {@code ./gradlew film -Pphysics -Pscene=cycle}.
 *
 * <p>To add one, write a method and add it to {@link #scenes}. This only looks like a test because that
 * is an easy way to start the simulated robot. It doesn't check anything, and ordinary test runs skip
 * it.
 */
@EnabledIfSystemProperty(named = FilmScenes.SCENE_PROPERTY, matches = ".+")
class FilmScenes {
    static final String SCENE_PROPERTY = "film.scene";
    private static final String RECORDING_PROPERTY = "film.recording";

    // Everything here is measured from red's wall and from the right edge of the field. See SimulatedRobot.x()
    private static final double HUB_X = 4.6115;
    private static final double HUB_Y = FieldConstants.FIELD_WIDTH / 2.0;
    private static final double BUMP_Y = 2.5; // Middle of the bump on the right side of the red hub

    /** A few seconds of robot actions. */
    private interface Scene {
        void play();
    }

    private final Map<String, Scene> scenes = Map.of(
            "drive", this::drive,
            "bump", this::bump,
            "intake", this::intake,
            "shoot", this::shoot,
            "cycle", this::cycle,
            "defense", this::defense);

    private SimulatedRobot robot;
    private PhysicsRecorder recorder = null;

    @Test
    void record() {
        String name = System.getProperty(SCENE_PROPERTY);
        Scene scene = scenes.get(name);
        if (scene == null) {
            throw new IllegalArgumentException(
                    "There is no scene called " + name + ". Choose from " + new TreeSet<>(scenes.keySet()));
        }
        robot = new SimulatedRobot();
        try {
            scene.play();
        } finally {
            if (recorder != null) {
                recorder.close();
            }
            robot.close();
        }
    }

    /** Everything after this is in the film. */
    private void startFilming() {
        recorder = new PhysicsRecorder(robot.world, Path.of(System.getProperty(RECORDING_PROPERTY)));
    }

    /** Drives around a square while turning. */
    private void drive() {
        robot.startAt(x(1.7), y(1.2), 0.0);
        startFilming();
        driveTo(3.1, 1.2, 90.0, 2.5, 1.2);
        driveTo(3.1, 2.7, 180.0, 2.5, 1.2);
        driveTo(1.7, 2.7, 270.0, 2.5, 1.2);
        driveTo(1.7, 1.2, 0.0, 2.5, 1.4);
    }

    /** Crosses the bump toward the middle of the field. */
    private void bump() {
        robot.startAt(x(2.8), y(BUMP_Y), 180.0);
        startFilming();
        driveTo(6.4, BUMP_Y, 180.0, 2.6, 2.6);
    }

    /** Drives through the fuel in the middle of the field with the intake out. */
    private void intake() {
        robot.startAt(x(6.3), y(5.0), 180.0);
        startFilming();
        robot.schedule(robot.intake.intake());
        driveTo(6.3, 5.0, 180.0, 1.6, 0.5);
        driveTo(8.5, 5.0, 180.0, 1.6, 1.8);
        robot.schedule(robot.intake.retractIntake());
        driveTo(7.4, 5.0, 180.0, 1.6, 1.2);
    }

    /** Spins up and shoots a hopper of fuel. */
    private void shoot() {
        robot.startAt(x(2.5), y(2.3), degreesToHub(2.5, 2.3));
        robot.sim.getFuel().preload(24);
        setHood();
        robot.run(0.5);
        startFilming();
        spinUp();
        robot.run(1.3);
        emptyHopper();
    }

    /** Crosses the bump, collects fuel, comes back and scores it. */
    private void cycle() {
        robot.startAt(x(2.6), y(BUMP_Y), 180.0);
        startFilming();
        driveTo(6.4, BUMP_Y, 180.0, 3.0, 1.9);
        robot.schedule(robot.intake.intake());
        driveTo(6.4, BUMP_Y, 180.0, 1.8, 0.4);
        driveTo(8.6, BUMP_Y, 180.0, 1.8, 1.8);
        robot.schedule(robot.intake.retractIntake());
        setHood();
        driveTo(6.4, BUMP_Y, 180.0, 3.0, 1.3);
        spinUp();
        driveTo(3.0, BUMP_Y, 180.0, 3.0, 1.8);
        driveTo(2.5, 2.3, degreesToHub(2.5, 2.3), 3.0, 1.4);
        emptyHopper();
    }

    /** Tries to get to our hub while a defender is in the way. */
    private void defense() {
        robot.startAt(x(1.6), y(HUB_Y - 1.0), 0.0);
        robot.sim.getOtherRobots().addDefender(new Pose2d(x(3.2), y(HUB_Y), Rotation2d.PI));
        startFilming();
        driveTo(3.6, HUB_Y, 0.0, 2.5, 2.5);
        driveTo(2.2, HUB_Y + 1.8, 0.0, 2.5, 1.5);
        driveTo(3.6, HUB_Y + 1.0, 0.0, 2.5, 2.5);
    }

    /** Moves the hood to the angle for shooting from (2.5, 2.3). It stays there afterwards. */
    private void setHood() {
        robot.schedule(robot.shooter.setHoodAngle(Degrees.of(8.0)));
    }

    /** Spins the flywheel up to the speed for shooting from (2.5, 2.3). */
    private void spinUp() {
        robot.schedule(robot.shooter.setFlywheelSpeed(RotationsPerSecond.of(29.0)));
    }

    private void emptyHopper() {
        robot.velocity = new ChassisVelocities();
        robot.schedule(robot.indexer.shoot(), robot.tower.shoot());
        robot.runUntil(() -> robot.sim.getFuel().getHeldCount() == 0, 6.0);
        robot.run(1.5); // Let the last ones land
    }

    private static double degreesToHub(double x, double y) {
        return Math.toDegrees(Math.atan2(HUB_Y - y, HUB_X - x));
    }

    /**
     * Drives in a straight line. Uses the robot's real position, so that it always goes the same way.
     *
     * @param maxSpeed in meters per second
     * @param seconds how long to keep going, whether or not the robot has arrived
     */
    private void driveTo(double x, double y, double degrees, double maxSpeed, double seconds) {
        robot.runUntil(
                () -> {
                    Pose2d pose = robot.world.getRobotPose().toPose2d();
                    double dx = x(x) - pose.getX();
                    double dy = y(y) - pose.getY();
                    double distance = Math.max(0.001, Math.hypot(dx, dy));
                    double speed = Math.min(maxSpeed, 3.0 * distance); // Slow down when getting close
                    double turn = Rotation2d.fromDegrees(degrees)
                            .minus(pose.getRotation())
                            .getRadians();
                    robot.velocity = new ChassisVelocities(
                                    dx / distance * speed, dy / distance * speed, Math.clamp(5.0 * turn, -5.0, 5.0))
                            .toRobotRelative(pose.getRotation());
                    return false;
                },
                seconds);
    }
}

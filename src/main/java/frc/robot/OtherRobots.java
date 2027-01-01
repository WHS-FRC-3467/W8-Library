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

import frc.lib.physics.OtherRobot;
import frc.lib.physics.OtherRobot.Behavior;
import frc.lib.physics.OtherRobotBehaviors;
import frc.lib.physics.PhysicsWorld;
import frc.lib.util.FieldUtil;
import frc.robot.commands.DriveCommands;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * The defenders and partners in the physics simulation. None are on the field at first.
 *
 * <p>Turn them on with the "Physics/Other Robot 1" (2, 3) choosers on the dashboard, or from Java,
 * for example in a test:
 *
 * <pre>{@code
 * sim.getOtherRobots().addDefender(new Pose2d(-5.3, 0.0, Rotation2d.ZERO));
 * }</pre>
 */
public final class OtherRobots {
    // The driver uses port 0
    static final int CONTROLLER_PORT = 1;

    /** What the dashboard can make a robot do. */
    enum Choice {
        OFF("Off"),
        STAND_STILL("Stand still"),
        DEFEND("Defend our hub"),
        CYCLE("Drive back and forth over the bump"),
        CONTROLLER("Second controller (port " + CONTROLLER_PORT + ")");

        final String label;

        Choice(String label) {
            this.label = label;
        }
    }

    /** One robot and its chooser. */
    private static final class Slot {
        final OtherRobot robot;
        final double side; // 1 or -1, so that cycling robots use different bumps
        final Selectable<Choice> chooser = new Selectable<>();
        Choice current = Choice.OFF;

        Slot(OtherRobot robot, double side) {
            this.robot = robot;
            this.side = side;
        }
    }

    private static final double MAX_ROTATION = 6.0; // Radians per second

    private static final double MAX_SPEED = 4.0; // Meters per second
    private static final double BUMP_SPEED = 2.5;
    private static final double HUB_X = -3.6475;
    private static final double BUMP_Y = 1.524; // From the middle of the field
    // Half of the hub, the whole defender, and half of our robot
    private static final double ROOM_TO_DEFEND_HUB = 0.6 + 0.9 + 0.45;

    // Where robots appear, for the red alliance: the first place with nobody near it
    private static final List<Translation2d> STARTING_PLACES = List.of(
            new Translation2d(-5.46, BUMP_Y),
            new Translation2d(-5.46, -BUMP_Y),
            new Translation2d(-5.46, 0.0),
            new Translation2d(-5.46, 3.18),
            new Translation2d(-5.46, -3.22));
    private static final double CLEAR_DISTANCE = 1.4;

    private final PhysicsWorld world;
    private final List<Slot> slots = new ArrayList<>();
    private final XboxController controller = new XboxController(CONTROLLER_PORT);

    // Read by the physics thread
    private volatile boolean enabled = false;
    private volatile ChassisVelocities controllerVelocity = new ChassisVelocities();

    /** Finds the robots in the model, and puts their choosers on the dashboard. */
    public OtherRobots(PhysicsWorld world) {
        this.world = world;
        for (String name : world.findFreeBodies("other_robot")) {
            Slot slot = new Slot(new OtherRobot(world, name), slots.size() % 2 == 0 ? 1.0 : -1.0);
            for (Choice choice : Choice.values()) {
                if (choice == Choice.OFF) {
                    slot.chooser.addDefault(choice.label, choice);
                } else {
                    slot.chooser.add(choice.label, choice);
                }
            }
            slots.add(slot);
            Tunables.publish("Physics/Other Robot " + slots.size(), slot.chooser);
        }
    }

    /**
     * Puts another robot on the field.
     *
     * @param pose where; must be empty
     * @param behavior what it does
     * @return the robot, to look at it or change its behavior later
     */
    public OtherRobot add(Pose2d pose, Behavior behavior) {
        OtherRobot robot = slots.stream()
                .map(slot -> slot.robot)
                .filter(r -> !r.isOnField())
                .findFirst()
                .orElseThrow(() -> new IllegalStateException(
                        "All other robots are in use. Raise the count in physics/other-robots.xml"));
        robot.placeOnField(pose, behavior);
        return robot;
    }

    /** Returns one of the robots, whether it is on the field or not. */
    OtherRobot get(int index) {
        return slots.get(index).robot;
    }

    /** Puts a robot on the field that keeps our robot away from our own hub. */
    public OtherRobot addDefender(Pose2d pose) {
        return add(pose, defendOurHub());
    }

    /** Takes all other robots off the field. */
    public void removeAll() {
        slots.forEach(slot -> slot.robot.removeFromField());
    }

    private Behavior defendOurHub() {
        return OtherRobotBehaviors.defend(
                () -> world.getRobotPose().toPose2d(),
                () -> FieldUtil.apply(new Translation2d(HUB_X, 0.0)),
                ROOM_TO_DEFEND_HUB,
                MAX_SPEED);
    }

    /** Obeys the dashboard and second controller, and logs. Call once per robot loop, from the robot thread. */
    public void periodic() {
        updateInputs();
        for (int i = 0; i < slots.size(); i++) {
            Choice choice = slots.get(i).chooser.getSelected();
            if (choice != null) {
                choose(i, choice);
            }
        }
        Logger.recordOutput(
                "Physics/OtherRobots",
                slots.stream()
                        .map(slot -> slot.robot)
                        .filter(OtherRobot::isOnField)
                        .map(OtherRobot::getPose)
                        .toArray(Pose3d[]::new));
    }

    /** Reads everything that comes from the driver station, for the physics thread to use. */
    void updateInputs() {
        enabled = RobotState.isEnabled();
        controllerVelocity = readController();
    }

    /** Makes a robot do what the dashboard says, if that changed. Leaves robots that were added from Java alone. */
    void choose(int index, Choice choice) {
        Slot slot = slots.get(index);
        if (choice == slot.current) {
            return;
        }
        slot.current = choice;
        if (choice == Choice.OFF) {
            slot.robot.removeFromField();
            return;
        }
        Behavior behavior =
                switch (choice) {
                    case DEFEND -> defendOurHub();
                    case CYCLE -> OtherRobotBehaviors.loop(bumpCycle(slot.side), BUMP_SPEED);
                    case CONTROLLER -> pose -> controllerVelocity;
                    default -> OtherRobotBehaviors.standStill();
                };
        // Like ours, they only move while the match is running
        Behavior whileEnabled = pose -> enabled ? behavior.getVelocity(pose) : new ChassisVelocities();
        if (slot.robot.isOnField()) {
            slot.robot.setBehavior(whileEnabled);
        } else {
            slot.robot.placeOnField(findStartingPlace(), whileEnabled);
        }
    }

    private static List<Pose2d> bumpCycle(double side) {
        double y = side * BUMP_Y;
        return List.of(
                FieldUtil.apply(new Pose2d(-1.86, y, Rotation2d.ZERO)),
                FieldUtil.apply(new Pose2d(-5.46, y, Rotation2d.ZERO)));
    }

    private Pose2d findStartingPlace() {
        List<Translation2d> robots = Stream.concat(
                        Stream.of(world.getRobotPose()), slots.stream().map(slot -> slot.robot.getPose()))
                .map(pose -> pose.toPose2d().getTranslation())
                .toList();
        List<Translation2d> places =
                STARTING_PLACES.stream().map(FieldUtil::apply).toList();
        Translation2d place = places.stream()
                .filter(p -> distanceToNearest(p, robots) > CLEAR_DISTANCE)
                .findFirst()
                // If every place is taken, the one with the most room
                .orElseGet(() -> places.stream()
                        .max(Comparator.comparingDouble(p -> distanceToNearest(p, robots)))
                        .orElseThrow());
        return new Pose2d(place, FieldUtil.apply(Rotation2d.ZERO));
    }

    private static double distanceToNearest(Translation2d place, List<Translation2d> robots) {
        return robots.stream().mapToDouble(place::getDistance).min().orElse(Double.MAX_VALUE);
    }

    /** Field-relative driving, from the same side of the field as our own driver. */
    private ChassisVelocities readController() {
        if (!controller.isConnected()) {
            return new ChassisVelocities();
        }
        // The same feel as our own robot. The controller has a deadband already
        Translation2d velocity =
                DriveCommands.getLinearVelocityFromJoysticks(-controller.getLeftY(), -controller.getLeftX());
        velocity = velocity.div(Math.max(1.0, velocity.getNorm())) // Corners of a stick can be past 1
                .times(MAX_SPEED)
                .rotateBy(FieldUtil.apply(Rotation2d.ZERO));
        double turn = -controller.getRightX();
        return new ChassisVelocities(velocity.getX(), velocity.getY(), turn * Math.abs(turn) * MAX_ROTATION);
    }
}

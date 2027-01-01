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

package frc.lib.physics;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Another robot in a {@link PhysicsWorld}, such as a defender or an alliance partner. It physically
 * pushes, and can be pushed.
 *
 * <p>It has no wheels or motors. Instead, one force and one torque push it toward the speed that its
 * {@link Behavior} wants. They are never more than tires could grip with the weight that is on them
 * right now, so it loses a pushing match that a real robot would lose, slides when it changes
 * direction too fast, and can't drive while it is in the air.
 *
 * <p>For a robot named "other_robot_0", the model must contain a body with that name, a {@code
 * <freejoint>} with that name, motors named x_, y_ and yaw_other_robot_0, and a touch sensor named
 * load_other_robot_0. See physics/other-robots.xml.
 */
public final class OtherRobot {
    /** Decides where a robot tries to go. {@link OtherRobotBehaviors} has some ready to use. */
    @FunctionalInterface
    public interface Behavior {
        /**
         * Called every {@link #BEHAVIOR_PERIOD_SECONDS} on the physics thread, so keep it quick.
         *
         * @param pose where the robot is
         * @return how fast it should try to move, relative to the field
         */
        ChassisVelocities getVelocity(Pose2d pose);
    }

    /** How often behaviors get to change their mind, like the robot loop of a real robot. */
    public static final double BEHAVIOR_PERIOD_SECONDS = 0.02;

    // All ESTIMATES of a typical robot
    private static final double GRIP = 0.8; // Coefficient of friction of the tires: what logs show for our own
    private static final double WHEEL_TO_CENTER = 0.4; // Meters
    private static final double STALL_FORCE = 900.0; // Newtons, from all drive motors when not moving
    private static final double FREE_SPEED = 5.0; // Meters per second, where the motors have no force left

    // From physics/other-robots.xml. Only used to choose how hard to push, so they needn't be exact
    private static final double MASS = 60.0; // kg
    private static final double YAW_INERTIA = 7.5; // kg m^2
    private static final double GRAVITY = 9.81;
    // How quickly it corrects its speed when grip allows. Short, so that brakes hold firmly
    private static final double RESPONSE_SECONDS = 0.005;
    // Placed slightly above the floor, so that it never starts inside it
    private static final double PLACING_HEIGHT = 0.01;

    /** One direction that the tires push in. The model reports the speed in that direction. */
    private static final class Tires implements PhysicsWorld.MotorPort {
        double force = 0.0; // Newtons, or newton-meters for yaw
        double velocity = 0.0;

        @Override
        public double getMechanismTorqueNewtonMeters() {
            return force;
        }

        @Override
        public void setMechanismState(double position, double velocity, double acceleration) {
            this.velocity = velocity;
        }
    }

    private final PhysicsWorld world;
    private final String name;
    private final Pose3d waitingPose;
    private final Tires x = new Tires();
    private final Tires y = new Tires();
    private final Tires yaw = new Tires();

    private Behavior behavior = OtherRobotBehaviors.standStill();
    private ChassisVelocities goal = new ChassisVelocities();
    private double nextBehaviorTime = 0.0;
    private boolean onField = false;

    /**
     * Finds the robot in the model. It stays outside the field until {@link #placeOnField}.
     *
     * @param world the world it is in
     * @param name name of its body
     */
    public OtherRobot(PhysicsWorld world, String name) {
        this.world = world;
        this.name = name;
        waitingPose = world.getBodyPose(name);
        connect("x_", x);
        connect("y_", y);
        connect("yaw_", yaw);
        world.getSensor("load_" + name); // Fail now with a clear message if it's missing
        world.addStepListener(this::update);
    }

    private void connect(String prefix, Tires tires) {
        if (!world.connectMotor(prefix + name, tires)) {
            throw new IllegalArgumentException("The physics model has no <motor> named " + prefix + name);
        }
    }

    /**
     * Puts the robot on the field, stationary. The spot must be empty.
     *
     * @param pose where
     * @param behavior what it does from now on
     */
    public void placeOnField(Pose2d pose, Behavior behavior) {
        world.runLocked(() -> {
            onField = true;
            setBehavior(behavior);
            move(new Pose3d(
                    new Translation3d(pose.getX(), pose.getY(), PLACING_HEIGHT), new Rotation3d(pose.getRotation())));
        });
    }

    /** Takes the robot off the field, to where it waited before. */
    public void removeFromField() {
        world.runLocked(() -> {
            onField = false;
            move(waitingPose);
        });
    }

    private void move(Pose3d pose) {
        x.force = 0.0;
        y.force = 0.0;
        yaw.force = 0.0;
        world.setFreeBody(name, pose, Translation3d.ZERO);
        world.updatePoses();
    }

    /** Changes what the robot does, without moving it. */
    public void setBehavior(Behavior behavior) {
        world.runLocked(() -> {
            this.behavior = behavior;
            nextBehaviorTime = 0.0;
        });
    }

    /** Returns whether the robot is on the field, as opposed to waiting outside it. */
    public boolean isOnField() {
        return world.locked(() -> onField);
    }

    /** Returns where the robot is. */
    public Pose3d getPose() {
        return world.getBodyPose(name);
    }

    /** Returns the robot's velocity in the field frame, in meters per second. */
    public Translation3d getVelocity() {
        return world.getFreeBodyVelocity(name);
    }

    /** Returns how hard the tires currently push the robot, in any direction, in newtons. */
    public double getTireForce() {
        return world.locked(() -> Math.hypot(x.force, y.force));
    }

    /** Works out the force for the next step. Runs on the physics thread after each step. */
    private void update() {
        if (!onField) {
            return;
        }
        Pose3d pose = getPose();
        double time = world.getTime();
        if (time >= nextBehaviorTime) {
            nextBehaviorTime = time + BEHAVIOR_PERIOD_SECONDS;
            goal = behavior.getVelocity(pose.toPose2d());
            if (goal.vx != 0.0 || goal.vy != 0.0 || goal.omega != 0.0) {
                world.wake(name);
            }
        }

        // The force that would reach the goal speed almost immediately, and stop it from rolling down a ramp
        ChassisVelocities relativeGoal = goal.toRobotRelative(pose.toPose2d().getRotation());
        Translation3d gravity = new Translation3d(0.0, 0.0, -GRAVITY)
                .rotateBy(pose.getRotation().inverse());
        double wantedX = MASS * ((relativeGoal.vx - x.velocity) / RESPONSE_SECONDS - gravity.getX());
        double wantedY = MASS * ((relativeGoal.vy - y.velocity) / RESPONSE_SECONDS - gravity.getY());
        double wantedYaw = YAW_INERTIA * (relativeGoal.omega - yaw.velocity) / RESPONSE_SECONDS;

        // What tires can do: nothing in the air, and less in one direction while also pushing in another
        double limit = GRIP * world.getSensor("load_" + name);
        boolean speedingUp = wantedX * x.velocity + wantedY * y.velocity > 0.0;
        if (speedingUp) {
            double speed = Math.hypot(x.velocity, y.velocity);
            limit = Math.min(limit, STALL_FORCE * Math.max(0.0, 1.0 - speed / FREE_SPEED));
        }
        double wanted = Math.hypot(Math.hypot(wantedX, wantedY), wantedYaw / WHEEL_TO_CENTER);
        double scale = wanted > limit ? limit / wanted : 1.0;
        x.force = wantedX * scale;
        y.force = wantedY * scale;
        yaw.force = wantedYaw * scale;
    }
}

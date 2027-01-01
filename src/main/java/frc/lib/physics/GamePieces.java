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

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Random;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * The game pieces in a {@link PhysicsWorld}, and what a robot does with them.
 *
 * <p>On the field, pieces are ordinary physical objects: they roll, bounce, fly and get pushed. What
 * happens <i>inside</i> the robot is simplified. A piece that reaches a running intake disappears
 * into the robot, and a launcher makes it reappear with the right position and velocity. Squishy
 * pieces being squeezed by rollers is not something a simulation can be trusted to get right.
 *
 * <p>The model must contain one body per piece, each with a {@code <freejoint>} of the same name.
 * MuJoCo's {@code <replicate>} makes many at once, naming them fuel_00, fuel_01 and so on. Pieces are
 * never created or destroyed. Ones that are not on the field wait outside it, at negative x.
 */
public final class GamePieces {
    /**
     * An axis-aligned box.
     *
     * @param min corner with the smallest x, y and z, in meters
     * @param max corner with the largest x, y and z, in meters
     */
    public record Box(Translation3d min, Translation3d max) {
        boolean contains(double x, double y, double z) {
            return x >= min.getX()
                    && x <= max.getX()
                    && y >= min.getY()
                    && y <= max.getY()
                    && z >= min.getZ()
                    && z <= max.getZ();
        }
    }

    /**
     * A piece leaving the robot.
     *
     * @param position where it leaves, relative to the robot
     * @param velocity how fast, relative to the robot, in meters per second
     */
    public record Launch(Translation3d position, Translation3d velocity) {}

    /** Takes in pieces that touch part of the robot. */
    private record Intake(Supplier<Box> zone, BooleanSupplier running) {}

    /** Somewhere on the field that pieces are scored. */
    private static final class Goal {
        final String name;
        final Box zone;
        final Launch exit;
        final double delaySeconds;
        final Deque<Double> exitTimes = new ArrayDeque<>();
        final Deque<Integer> pieces = new ArrayDeque<>();
        int scored = 0;

        Goal(String name, Box zone, Launch exit, double delaySeconds) {
            this.name = name;
            this.zone = zone;
            this.exit = exit;
            this.delaySeconds = delaySeconds;
        }
    }

    // Checking hundreds of pieces after every physics step would waste a lot of time
    private static final double CHECK_PERIOD_SECONDS = 0.01;
    private static final double WAITING_AREA_X = -5.0;
    private static final double WAITING_SPACING = 0.25;
    private static final int WAITING_COLUMNS = 10;

    private final PhysicsWorld world;
    private final String name;
    private final double radius;
    private final int capacity;
    private final List<String> bodies;
    private final int count;
    private final boolean[] onField;
    private final Deque<Integer> held = new ArrayDeque<>();
    private final List<Intake> intakes = new ArrayList<>();
    private final List<Goal> goals = new ArrayList<>();
    private final Random random = new Random(3467); // Fixed seed, so runs can be repeated
    private double nextCheckTime = 0.0;
    private Hopper hopper = null; // If there is one, "held" is not used

    /**
     * Finds the pieces in the model.
     *
     * @param world the world they are in
     * @param name what the names of their bodies start with, e.g. "fuel"; also used for logging
     * @param radius their radius in meters
     * @param capacity how many the robot can hold
     */
    public GamePieces(PhysicsWorld world, String name, double radius, int capacity) {
        this.world = world;
        this.name = name;
        this.radius = radius;
        this.capacity = capacity;
        bodies = world.findFreeBodies(name);
        count = bodies.size();
        onField = new boolean[count];
        world.runLocked(() -> {
            for (int piece = 0; piece < count; piece++) {
                onField[piece] = position(piece).getX() > WAITING_AREA_X / 2.0;
                if (!onField[piece]) {
                    putAway(piece);
                }
            }
        });
        world.addStepListener(this::update);
    }

    /**
     * Adds an intake.
     *
     * @param zone the space, relative to the robot, in which a piece's center must be to be taken in.
     *     Asked for again each time, so it can move with the mechanism.
     * @param running whether the intake is currently pulling pieces in
     */
    public void addIntake(Supplier<Box> zone, BooleanSupplier running) {
        world.runLocked(() -> intakes.add(new Intake(zone, running)));
    }

    /**
     * Adds a goal that gives pieces back.
     *
     * @param name name to log the score under
     * @param zone the space, on the field, in which a piece's center must be to count
     * @param exit where scored pieces come back onto the field, and how fast
     * @param delaySeconds how long they take to come back
     */
    public void addGoal(String name, Box zone, Launch exit, double delaySeconds) {
        world.runLocked(() -> goals.add(new Goal(name, zone, exit, delaySeconds)));
    }

    /**
     * Puts pieces that are waiting outside the field into the robot. Use for preloads.
     *
     * @param number how many the robot should be holding. With a {@link Hopper}, it gets fewer if they
     *     don't fit.
     */
    public void preload(int number) {
        world.runLocked(() -> {
            List<Integer> spares = new ArrayList<>();
            for (int piece = 0; piece < count; piece++) {
                if (!onField[piece] && !held.contains(piece)) {
                    spares.add(piece);
                }
            }
            goals.forEach(goal -> spares.removeAll(goal.pieces)); // Those are on their way back to the field
            if (hopper != null) {
                hopper.preload(spares, number);
                return;
            }
            while (held.size() < number && !spares.isEmpty()) {
                int piece = spares.remove(0);
                held.add(piece);
                world.addToRobotMass(bodies.get(piece));
            }
        });
    }

    /**
     * Shoots or drops a piece that the robot is holding.
     *
     * @param launch how it leaves the robot
     * @return false if the robot is empty
     */
    public boolean launch(Launch launch) {
        return world.locked(() -> {
            if (hopper != null) {
                return hopper.launchAny(launch);
            }
            Integer piece = held.poll();
            if (piece == null) {
                return false;
            }
            world.removeFromRobotMass(bodies.get(piece));
            launchPiece(piece, launch);
            return true;
        });
    }

    /** Puts a piece somewhere on the robot, with a velocity relative to the robot. */
    void launchPiece(int piece, Launch launch) {
        Pose3d robot = world.getRobotPose();
        Translation3d offset = launch.position().rotateBy(robot.getRotation());
        // A point on a turning robot moves faster than its center: v + (angular velocity x offset)
        Translation3d spin = world.getRobotAngularVelocity().rotateBy(robot.getRotation());
        Translation3d velocity = launch.velocity()
                .rotateBy(robot.getRotation())
                .plus(world.getRobotVelocity())
                .plus(new Translation3d(
                        spin.getY() * offset.getZ() - spin.getZ() * offset.getY(),
                        spin.getZ() * offset.getX() - spin.getX() * offset.getZ(),
                        spin.getX() * offset.getY() - spin.getY() * offset.getX()));
        place(piece, robot.getTranslation().plus(offset), velocity);
    }

    void setHopper(Hopper hopper) {
        world.runLocked(() -> this.hopper = hopper);
    }

    String body(int piece) {
        return bodies.get(piece);
    }

    double radius() {
        return radius;
    }

    /**
     * Changes what all pieces collide with.
     *
     * @param collisions what they collide with from now on
     */
    public void setCollisions(Hopper.Collisions collisions) {
        for (String body : bodies) {
            world.setCollisions(body, collisions.type(), collisions.affinity());
        }
    }

    /** Returns how many pieces the robot is holding. */
    public int getHeldCount() {
        return world.locked(() -> hopper != null ? hopper.count() : held.size());
    }

    /** Returns how many pieces exist, wherever they are. */
    public int getTotalCount() {
        return count;
    }

    /** Returns how many pieces have been scored in a goal. */
    public int getScore(String goalName) {
        return world.locked(() -> goals.stream()
                .filter(goal -> goal.name.equals(goalName))
                .mapToInt(goal -> goal.scored)
                .sum());
    }

    /** Returns where every piece on the field is. Held and waiting pieces are left out. */
    public Translation3d[] getFieldPositions() {
        return world.locked(() -> {
            List<Translation3d> positions = new ArrayList<>(count);
            for (int piece = 0; piece < count; piece++) {
                if (onField[piece] && (hopper == null || !hopper.isHolding(piece))) {
                    positions.add(position(piece));
                }
            }
            return positions.toArray(Translation3d[]::new);
        });
    }

    /** Returns where every held piece is on the field. Empty without a {@link Hopper}. */
    public Translation3d[] getHeldPositions() {
        return world.locked(() -> hopper != null ? hopper.positions() : new Translation3d[0]);
    }

    /** Logs the pieces. Call once per robot loop, from the robot thread. */
    public void log() {
        Logger.recordOutput("Physics/" + name + "/OnField", getFieldPositions());
        Logger.recordOutput("Physics/" + name + "/InRobot", getHeldPositions());
        Logger.recordOutput("Physics/" + name + "/Held", getHeldCount());
        for (Goal goal : world.locked(() -> List.copyOf(goals))) {
            Logger.recordOutput("Physics/" + name + "/Scored/" + goal.name, getScore(goal.name));
        }
    }

    /** Runs on the physics thread after each step. */
    private void update() {
        double time = world.getTime();
        if (time < nextCheckTime) {
            return;
        }
        nextCheckTime = time + CHECK_PERIOD_SECONDS;

        Pose3d robot = world.getRobotPose();
        Rotation3d fieldToRobot = robot.getRotation().inverse();
        List<Box> runningIntakes = intakes.stream()
                .filter(intake -> intake.running().getAsBoolean())
                .map(intake -> intake.zone().get())
                .toList();

        for (int piece = 0; piece < count; piece++) {
            if (!onField[piece]) {
                continue;
            }
            Translation3d position = position(piece);
            for (Goal goal : goals) {
                if (goal.zone.contains(position.getX(), position.getY(), position.getZ())) {
                    goal.scored++;
                    goal.pieces.add(piece);
                    goal.exitTimes.add(time + goal.delaySeconds);
                    putAway(piece);
                }
            }
            if (!onField[piece] || held.size() >= capacity || runningIntakes.isEmpty()) {
                continue;
            }
            Translation3d relative = position.minus(robot.getTranslation());
            if (Math.abs(relative.getX()) > 1.5 || Math.abs(relative.getY()) > 1.5) {
                continue; // Nowhere near the robot
            }
            Translation3d inRobot = relative.rotateBy(fieldToRobot);
            if (runningIntakes.stream().anyMatch(box -> box.contains(inRobot.getX(), inRobot.getY(), inRobot.getZ()))) {
                hold(piece);
            }
        }

        for (Goal goal : goals) {
            if (!goal.exitTimes.isEmpty() && goal.exitTimes.peek() <= time) {
                goal.exitTimes.remove();
                // Spread them out a little, so that they don't all follow the same path
                Translation3d scatter = new Translation3d(0.0, random.nextDouble(-0.4, 0.4), 0.0);
                place(goal.pieces.remove(), goal.exit.position().plus(scatter), goal.exit.velocity());
            }
        }
    }

    Translation3d position(int piece) {
        String body = hopper != null ? hopper.bodyOf(piece) : bodies.get(piece);
        return world.getBodyPose(body).getTranslation();
    }

    private void place(int piece, Translation3d position, Translation3d velocity) {
        onField[piece] = true;
        world.setFreeBody(bodies.get(piece), new Pose3d(position, Rotation3d.ZERO), velocity);
    }

    private void hold(int piece) {
        putAway(piece);
        held.add(piece);
        world.addToRobotMass(bodies.get(piece));
    }

    /** Moves a piece to its own spot outside the field, where it touches nothing but the floor. */
    private void putAway(int piece) {
        onField[piece] = false;
        moveOutside(piece);
    }

    /** Moves only a piece's body outside the field, because something else stands in for it. */
    void moveOutside(int piece) {
        world.setFreeBody(
                bodies.get(piece),
                new Pose3d(
                        new Translation3d(
                                WAITING_AREA_X - WAITING_SPACING * (piece % WAITING_COLUMNS),
                                WAITING_SPACING * Math.floorDiv(piece, WAITING_COLUMNS),
                                radius),
                        Rotation3d.ZERO),
                Translation3d.ZERO);
    }
}

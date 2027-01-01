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

import frc.lib.physics.GamePieces.Box;
import frc.lib.physics.GamePieces.Launch;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;
import java.util.function.Predicate;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Lets the robot carry game pieces for real: they stay in the simulation, roll around between the
 * robot's walls, and are moved by its rollers. Without one of these, {@link GamePieces} takes pieces
 * out of the simulation while the robot holds them.
 *
 * <p>There is little to do here, because walls and rollers in the robot's model do the work. This
 * counts the pieces inside, puts preloads in, and launches the ones that reach the shooter. Launches
 * are calculated instead of simulated, because a ball squeezed by a fast flywheel changes speed in a
 * few milliseconds, which contact between hard shapes gets wrong.
 *
 * <p>Pieces inside are the most expensive to simulate, because they all touch each other and the robot. If the
 * model has bodies whose names start with {@link #STAND_IN}, they take the place of pieces while those are
 * packed together. A stand-in looks and weighs the same, but can't turn. That saves a lot of work, and packed
 * pieces can hardly turn anyway.
 *
 * <p>How many pieces fit and how fast they feed are results of the model, not settings.
 */
public final class Hopper {
    /**
     * What pieces collide with, as bit masks that are explained in the world's model file.
     *
     * @param type like contype in the model
     * @param affinity like conaffinity in the model. Use only bits that the pieces have in the model
     */
    public record Collisions(int type, int affinity) {}

    /** What the names of stand-ins start with. See {@link PhysicsWorld#findSlidingBodies}. */
    static final String STAND_IN = "held";

    private static final double CHECK_PERIOD_SECONDS = 0.01;
    private static final double NEARBY_METERS = 1.5;
    // Preloads go in a grid with this many steps per piece, wherever there is room
    private static final int GRID_STEPS = 10;
    // How far outside the packed space a stand-in stays one, so that pieces at the edge don't keep switching
    private static final double STAND_IN_MARGIN_METERS = 0.03;
    // By then a launched piece has left the robot, even if it is slow
    private static final double LAUNCH_SECONDS = 0.1;

    private final PhysicsWorld world;
    private final GamePieces pieces;
    private final double spacing;
    private final Supplier<List<Box>> inside;
    private final Supplier<List<Box>> packed;
    private final Supplier<List<Box>> preloadSpace;
    private final Collisions normal;
    private final Collisions launched;

    private List<Integer> held = new ArrayList<>();
    private final Map<Integer, Double> launchTimes = new HashMap<>();
    private final Map<Integer, String> standIns = new HashMap<>(); // By the piece they stand in for
    private final Deque<String> freeStandIns;
    private double nextCheckTime = 0.0;

    /**
     * Makes the robot hold pieces for real. Don't also add intakes to the {@link GamePieces}.
     *
     * @param world the world the robot is in
     * @param pieces the pieces
     * @param inside space, relative to the robot, where the center of a piece is when the robot is
     *     holding it. Asked for again each time, so it can change with the mechanisms.
     * @param packed space, relative to the robot, where held pieces don't need to roll, so stand-ins can be used.
     *     Leave out where they climb over something to get in or out: without rolling, they get stuck there.
     * @param preloadSpace space, relative to the robot, where the center of a preloaded piece can be
     *     without touching the robot
     * @param normal what pieces collide with
     * @param launched what a piece collides with while leaving the robot. This must leave out the
     *     robot and other pieces, or they would change the launch.
     */
    public Hopper(
            PhysicsWorld world,
            GamePieces pieces,
            Supplier<List<Box>> inside,
            Supplier<List<Box>> packed,
            Supplier<List<Box>> preloadSpace,
            Collisions normal,
            Collisions launched) {
        this.world = world;
        this.pieces = pieces;
        this.inside = inside;
        this.packed = packed;
        this.preloadSpace = preloadSpace;
        this.normal = normal;
        this.launched = launched;
        spacing = 2.0 * pieces.radius() + 0.001;
        freeStandIns = new ArrayDeque<>(world.findSlidingBodies(STAND_IN));
        world.setCargo(() -> findHeld().stream().map(this::bodyOf).toList());
        pieces.setHopper(this);
        world.addStepListener(this::update);
    }

    /**
     * Launches every held piece that has reached the shooter. Call after each physics step.
     *
     * @param ready whether a piece at this position, relative to the robot, is ready
     * @param launch how a piece at this position, relative to the robot, leaves
     * @return how many were launched
     */
    public int launch(Predicate<Translation3d> ready, Function<Translation3d, Launch> launch) {
        return world.locked(() -> {
            Pose3d robot = world.getRobotPose();
            int count = 0;
            for (int piece : List.copyOf(held)) {
                Translation3d position = inRobot(piece, robot);
                if (ready.test(position)) {
                    launch(piece, launch.apply(position));
                    count++;
                }
            }
            return count;
        });
    }

    /** Launches the piece that has been checked first, wherever it is. */
    boolean launchAny(Launch launch) {
        if (held.isEmpty()) {
            return false;
        }
        launch(held.get(0), launch);
        return true;
    }

    private void launch(int piece, Launch launch) {
        held.remove(Integer.valueOf(piece));
        launchTimes.put(piece, world.getTime());
        removeStandIn(piece);
        world.setCollisions(pieces.body(piece), launched.type(), launched.affinity());
        pieces.launchPiece(piece, launch);
    }

    /** Returns the name of the body that currently is this piece: its own, or its stand-in's. */
    String bodyOf(int piece) {
        String standIn = standIns.get(piece);
        return standIn != null ? standIn : pieces.body(piece);
    }

    /** Uses stand-ins for the packed pieces. If there are too few, some pieces stay themselves. */
    private void updateStandIns() {
        boolean changed = false;
        Pose3d robot = world.getRobotPose();
        List<Box> spaces = packed.get();
        for (int piece : List.copyOf(standIns.keySet())) {
            if (!held.contains(piece) || !isInside(inRobot(piece, robot), spaces, STAND_IN_MARGIN_METERS)) {
                Translation3d position = pieces.position(piece);
                Translation3d velocity = world.getSlidingBodyVelocity(standIns.get(piece));
                removeStandIn(piece);
                world.setFreeBody(pieces.body(piece), new Pose3d(position, Rotation3d.ZERO), velocity);
                changed = true;
            }
        }
        for (int piece : held) {
            if (!standIns.containsKey(piece)
                    && !freeStandIns.isEmpty()
                    && isInside(inRobot(piece, robot), spaces, 0.0)) {
                String standIn = freeStandIns.remove();
                world.setSlidingBody(standIn, pieces.position(piece), world.getFreeBodyVelocity(pieces.body(piece)));
                standIns.put(piece, standIn);
                pieces.moveOutside(piece);
                changed = true;
            }
        }
        if (changed) {
            world.updatePoses(); // Other code might ask where they are before the next step
        }
    }

    /** Puts a piece's stand-in away, if it has one. The piece itself must then be put where it should be. */
    private void removeStandIn(int piece) {
        String standIn = standIns.remove(piece);
        if (standIn != null) {
            world.setSlidingBody(standIn, world.getModelPosition(standIn), Translation3d.ZERO);
            freeStandIns.add(standIn);
        }
    }

    int count() {
        return held.size();
    }

    boolean isHolding(int piece) {
        return held.contains(piece);
    }

    Translation3d[] positions() {
        return held.stream().map(pieces::position).toArray(Translation3d[]::new);
    }

    /**
     * Makes the robot hold {@code number} pieces, or as many as there is room for. Pieces it already holds
     * are stacked again with the new ones, because pieces that have rolled around leave no room.
     */
    void preload(List<Integer> spares, int number) {
        held = findHeld();
        List<Translation3d> spots = findSpots(Math.min(number, held.size() + spares.size()));
        if (spots.size() <= held.size()) {
            return;
        }
        List<Integer> loaded = new ArrayList<>(held);
        loaded.addAll(spares.subList(0, spots.size() - held.size()));
        for (int i = 0; i < loaded.size(); i++) {
            removeStandIn(loaded.get(i)); // It gets one again at the next check
            pieces.launchPiece(loaded.get(i), new Launch(spots.get(i), Translation3d.ZERO));
        }
        held = loaded;
        world.updatePoses();
    }

    /** Finds places for preloaded pieces that don't overlap, from the bottom up. */
    private List<Translation3d> findSpots(int number) {
        List<Translation3d> spots = new ArrayList<>();
        double step = spacing / GRID_STEPS;
        double apart = spacing - 1e-6; // Leaves room for rounding
        for (Box box : preloadSpace.get()) {
            for (double z = box.min().getZ(); z <= box.max().getZ(); z += step) {
                for (double x = box.max().getX(); x >= box.min().getX(); x -= step) {
                    for (double y = box.min().getY(); y <= box.max().getY(); y += step) {
                        Translation3d spot = new Translation3d(x, y, z);
                        if (spots.size() < number
                                && spots.stream().allMatch(other -> other.getDistance(spot) >= apart)) {
                            spots.add(spot);
                        }
                    }
                }
            }
        }
        return spots;
    }

    /** Runs on the physics thread after each step. */
    private void update() {
        double time = world.getTime();
        if (time < nextCheckTime) {
            return;
        }
        nextCheckTime = time + CHECK_PERIOD_SECONDS;
        launchTimes.entrySet().removeIf(entry -> {
            boolean left = time > entry.getValue() + LAUNCH_SECONDS;
            if (left) {
                world.setCollisions(pieces.body(entry.getKey()), normal.type(), normal.affinity());
            }
            return left;
        });
        held = findHeld();
        updateStandIns();
    }

    private List<Integer> findHeld() {
        Pose3d robot = world.getRobotPose();
        List<Box> spaces = inside.get();
        List<Integer> found = new ArrayList<>();
        for (int piece = 0; piece < pieces.getTotalCount(); piece++) {
            if (launchTimes.containsKey(piece)
                    || pieces.position(piece).getDistance(robot.getTranslation()) > NEARBY_METERS) {
                continue;
            }
            if (isInside(inRobot(piece, robot), spaces, 0.0)) {
                found.add(piece);
            }
        }
        return found;
    }

    private static boolean isInside(Translation3d position, List<Box> spaces, double margin) {
        return spaces.stream()
                .anyMatch(box -> position.getX() > box.min().getX() - margin
                        && position.getY() > box.min().getY() - margin
                        && position.getZ() > box.min().getZ() - margin
                        && position.getX() < box.max().getX() + margin
                        && position.getY() < box.max().getY() + margin
                        && position.getZ() < box.max().getZ() + margin);
    }

    private Translation3d inRobot(int piece, Pose3d robot) {
        Rotation3d fieldToRobot = robot.getRotation().inverse();
        return pieces.position(piece).minus(robot.getTranslation()).rotateBy(fieldToRobot);
    }
}

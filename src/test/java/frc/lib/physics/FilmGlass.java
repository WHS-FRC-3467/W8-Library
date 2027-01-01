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

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_BOOLEAN;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_FLOAT;
import static java.lang.foreign.ValueLayout.JAVA_INT;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

/**
 * Turns parts of the field that hide the robot from the camera into glass.
 *
 * <p>It shoots rays from the camera to the robot. Whatever solid, fixed thing they hit first is in the
 * way.
 */
final class FilmGlass {
    // Offsets into mjModel, from physics/mujoco_layout.py
    private static final long MODEL_BODY_WELDID = 1864;
    private static final long MODEL_GEOM_BODYID = 2504;
    private static final long MODEL_GEOM_RGBA = 2680;

    private static final float GLASS = 0.12f; // Opacity
    private static final float SOLID = 0.5f; // Anything less opaque can already be seen through
    private static final double PAST_SURFACE = 0.001;

    // Points on the robot that should be visible, in meters from its origin along the field's axes
    private static final double[][] TARGETS = {
        {0.0, 0.0, 0.3}, {0.3, 0.3, 0.3}, {0.3, -0.3, 0.3}, {-0.3, 0.3, 0.3}, {-0.3, -0.3, 0.3},
    };

    private final Arena arena = Arena.ofAuto();
    private final MuJoCo mujoco;
    private final MethodHandle ray;
    private final MemorySegment from = arena.allocate(JAVA_DOUBLE, 3);
    private final MemorySegment direction = arena.allocate(JAVA_DOUBLE, 3);
    private final MemorySegment hit = arena.allocate(JAVA_INT);
    private final MemorySegment geomBody;
    private final MemorySegment bodyWeld;
    private final MemorySegment geomColor;

    FilmGlass(Path library, MuJoCo mujoco) {
        this.mujoco = mujoco;
        ray = MuJoCo.bind(
                SymbolLookup.libraryLookup(library, Arena.global()),
                "mj_ray",
                FunctionDescriptor.of(
                        JAVA_DOUBLE,
                        ADDRESS,
                        ADDRESS,
                        ADDRESS,
                        ADDRESS,
                        ADDRESS,
                        JAVA_BOOLEAN,
                        JAVA_INT,
                        ADDRESS,
                        ADDRESS));
        geomBody = modelArray(MODEL_GEOM_BODYID);
        bodyWeld = modelArray(MODEL_BODY_WELDID);
        geomColor = modelArray(MODEL_GEOM_RGBA);
    }

    private MemorySegment modelArray(long offset) {
        MemorySegment model = mujoco.modelPointer().reinterpret(offset + ADDRESS.byteSize());
        return model.get(ADDRESS, offset).reinterpret(Long.MAX_VALUE);
    }

    /** Makes everything see-through that is between the camera and the robot at this moment. */
    void clear(FilmRenderer.View view) {
        // The camera's position, from MuJoCo's definitions of azimuth and elevation
        double azimuth = Math.toRadians(view.azimuth());
        double elevation = Math.toRadians(view.elevation());
        double[] camera = {
            view.x() - view.distance() * Math.cos(elevation) * Math.cos(azimuth),
            view.y() - view.distance() * Math.cos(elevation) * Math.sin(azimuth),
            view.z() - view.distance() * Math.sin(elevation)
        };
        int robot = mujoco.id(MuJoCo.BODY, PhysicsWorld.ROBOT_BODY);
        for (double[] target : TARGETS) {
            double[] toRobot = new double[3];
            for (int axis = 0; axis < 3; axis++) {
                toRobot[axis] = mujoco.bodyPosition(robot, axis) + target[axis] - camera[axis];
            }
            clearRay(camera, toRobot);
        }
    }

    private void clearRay(double[] camera, double[] toRobot) {
        double length = Math.sqrt(toRobot[0] * toRobot[0] + toRobot[1] * toRobot[1] + toRobot[2] * toRobot[2]);
        double travelled = 0.0; // As a fraction of the way to the robot
        while (travelled < 1.0) {
            for (int axis = 0; axis < 3; axis++) {
                from.setAtIndex(JAVA_DOUBLE, axis, camera[axis] + travelled * toRobot[axis]);
                direction.setAtIndex(JAVA_DOUBLE, axis, toRobot[axis]);
            }
            double distance = (double) MuJoCo.call(
                    ray,
                    mujoco.modelPointer(),
                    mujoco.dataPointer(),
                    from,
                    direction,
                    MemorySegment.NULL,
                    true,
                    -1,
                    hit,
                    MemorySegment.NULL);
            travelled += distance + PAST_SURFACE / length;
            if (distance < 0.0 || travelled >= 1.0) {
                return;
            }
            int geom = hit.get(JAVA_INT, 0);
            int body = geomBody.getAtIndex(JAVA_INT, geom);
            boolean fixed = bodyWeld.getAtIndex(JAVA_INT, body) == 0; // Attached to the world
            if (fixed && opacity(geom) > SOLID) {
                geomColor.setAtIndex(JAVA_FLOAT, 4L * geom + 3, GLASS);
            }
        }
    }

    private float opacity(int geom) {
        return geomColor.getAtIndex(JAVA_FLOAT, 4L * geom + 3);
    }
}

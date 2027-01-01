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

import frc.lib.physics.FilmRenderer.View;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.function.ToDoubleFunction;

/** Ways to point the camera at the robot. */
enum FilmCamera {
    /** Moves along with the robot, looking toward the red alliance from above. */
    FOLLOW,
    /** The whole field, from above. */
    FIELD,
    /** Stands still beside the robot's path and sees all of it, from low down. Good for bumps. */
    SIDE,
    /** Stands still beside where the robot ends up, and sees 3 m in front of it. Good for shooting. */
    SHOOT;

    /** Where the robot is in one picture, in field coordinates. Heading is in degrees. */
    record RobotPosition(double x, double y, double heading) {}

    // How much is visible at a distance of 1 m. MuJoCo's camera sees 45 degrees from top to bottom
    private static final double VISIBLE_HEIGHT = 2.0 * Math.tan(Math.toRadians(45.0 / 2.0));
    // The camera follows the average over this many seconds before and after, so that it glides and
    // you can see the robot speed up and slow down
    private static final double FOLLOW_SMOOTHING_SECONDS = 0.4;
    private static final double FIELD_LENGTH = 16.52;

    static FilmCamera parse(String name) {
        try {
            return valueOf(name.toUpperCase(Locale.ROOT));
        } catch (IllegalArgumentException e) {
            throw new IllegalArgumentException("There is no camera called " + name + ". Choose from "
                    + Arrays.toString(values()).toLowerCase(Locale.ROOT));
        }
    }

    /**
     * Plans the camera's position in every picture.
     *
     * @param robot where the robot is in every picture
     * @param secondsPerPicture simulated time between pictures
     * @param aspectRatio width of the picture divided by its height
     */
    View[] plan(List<RobotPosition> robot, double secondsPerPicture, double aspectRatio) {
        View[] views = new View[robot.size()];
        switch (this) {
            case FOLLOW -> {
                int around = (int) Math.round(FOLLOW_SMOOTHING_SECONDS / secondsPerPicture);
                for (int i = 0; i < views.length; i++) {
                    // Near the start and end, average over less time instead of only one side
                    int reach = Math.min(around, Math.min(i, views.length - 1 - i));
                    List<RobotPosition> nearby = robot.subList(i - reach, i + reach + 1);
                    double x = average(nearby, RobotPosition::x);
                    double y = average(nearby, RobotPosition::y);
                    views[i] = new View(x, y, 0.35, 3.6, 25.0, -22.0);
                }
            }
            case FIELD -> {
                double distance = 1.08 * FIELD_LENGTH / (VISIBLE_HEIGHT * aspectRatio);
                Arrays.fill(views, new View(0.0, -0.3, 0.0, distance, 90.0, -50.0));
            }
            case SIDE -> {
                double minX = robot.stream().mapToDouble(RobotPosition::x).min().orElseThrow();
                double maxX = robot.stream().mapToDouble(RobotPosition::x).max().orElseThrow();
                double minY = robot.stream().mapToDouble(RobotPosition::y).min().orElseThrow();
                double maxY = robot.stream().mapToDouble(RobotPosition::y).max().orElseThrow();
                boolean alongX = maxX - minX >= maxY - minY;
                double path = Math.max(maxX - minX, maxY - minY);
                double distance = Math.max(2.5, (path + 2.2) / (VISIBLE_HEIGHT * aspectRatio));
                double azimuth = alongX ? 90.0 : 0.0;
                Arrays.fill(views, new View((minX + maxX) / 2.0, (minY + maxY) / 2.0, 0.35, distance, azimuth, -16.0));
            }
            case SHOOT -> {
                RobotPosition end = robot.get(robot.size() - 1);
                double heading = Math.toRadians(end.heading);
                double x = end.x + 1.2 * Math.cos(heading);
                double y = end.y + 1.2 * Math.sin(heading);
                Arrays.fill(views, new View(x, y, 1.15, 4.2, end.heading + 90.0, -8.0));
            }
        }
        return views;
    }

    private static double average(List<RobotPosition> robot, ToDoubleFunction<RobotPosition> value) {
        return robot.stream().mapToDouble(value).average().orElseThrow();
    }
}

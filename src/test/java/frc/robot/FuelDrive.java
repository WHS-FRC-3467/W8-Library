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

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * A brisk drive through the fuel with the intake out, with stops and turns, like an auto that collects
 * fuel. The tests of both ways of holding fuel use it.
 */
final class FuelDrive {
    private FuelDrive() {}

    /**
     * Drives, and compares where the robot thinks it is with where it is.
     *
     * <p>If fuel gets in the way of the wheels, for example because fuel that is squeezed under the intake
     * lifts them, they slip. Then this grows, and autos miss their targets.
     *
     * @return the largest distance between the two along the way, in meters
     */
    static double largestPoseError(SimulatedRobot robot) {
        robot.startAt(x(6.2), y(6.0), 180.0); // The intake is at the back, so it faces the fuel
        robot.schedule(robot.intake.intake());
        robot.run(0.8);
        double largest = 0.0;
        // Speeds in m/s and rad/s, and how long to drive like that in seconds
        double[][] legs = {
            {-1.6, 0.0, 0.0, 1.0}, // Into the fuel
            {0.0, 0.0, 0.0, 0.3},
            {0.0, 0.0, -3.1, 0.3}, // Turn to face up the field...
            {-1.6, 0.0, 0.0, 1.6}, // ...and collect along the middle of it
            {0.0, 0.0, 0.0, 0.3},
            {0.0, 1.6, 0.0, 1.2}, // Out sideways
            {0.0, 0.0, 0.0, 0.3},
        };
        for (double[] leg : legs) {
            robot.rampTo(leg[0], leg[1], leg[2]);
            for (double time = 0.0; time < leg[3]; time += 0.1) {
                robot.run(0.1);
                largest = Math.max(largest, poseError(robot));
            }
        }
        robot.velocity = new ChassisVelocities();
        System.out.printf("Largest difference between the real and estimated position: %.2f m%n", largest);
        return largest;
    }

    private static double poseError(SimulatedRobot robot) {
        Pose2d estimated = GlobalPoseEstimator.getInstance().getEstimatedPose();
        Pose2d real = robot.world.getRobotPose().toPose2d();
        return real.getTranslation().getDistance(estimated.getTranslation());
    }
}

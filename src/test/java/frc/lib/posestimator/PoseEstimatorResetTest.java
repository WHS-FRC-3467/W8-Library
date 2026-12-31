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

package frc.lib.posestimator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Seconds;

import frc.lib.posestimator.PoseEstimator.VisionPoseObservation;
import frc.lib.posestimator.SwerveOdometry.OdometryObservation;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

/** Checks which vision frames the pose estimator uses around a pose reset. */
class PoseEstimatorResetTest {
    private static final Pose2d OLD_POSE = new Pose2d(2.0, 4.0, Rotation2d.ZERO);
    private static final Pose2d NEW_POSE = new Pose2d(13.0, 6.0, Rotation2d.ZERO);

    private final PoseEstimator estimator = new PoseEstimator(
            new SwerveDriveKinematics(
                    new Translation2d(0.3, 0.3),
                    new Translation2d(0.3, -0.3),
                    new Translation2d(-0.3, 0.3),
                    new Translation2d(-0.3, -0.3)),
            0.3,
            0.15);

    /** Adds stationary odometry samples every 20 ms. */
    private void addOdometry(double fromSeconds, double toSeconds) {
        for (double t = fromSeconds; t < toSeconds; t += 0.02) {
            SwerveModulePosition[] positions = new SwerveModulePosition[4];
            for (int i = 0; i < positions.length; i++) {
                positions[i] = new SwerveModulePosition();
            }
            estimator.addOdometryObservation(
                    new OdometryObservation(Seconds.of(t), positions, Optional.of(Rotation2d.ZERO)));
        }
    }

    private void addVision(double timestampSeconds, Pose2d pose) {
        estimator.addVisionObservation(
                new VisionPoseObservation(timestampSeconds, pose, 2.0, List.of(), 0.02, Double.POSITIVE_INFINITY));
    }

    private void assertEstimateNear(Pose2d expected) {
        assertEquals(
                0.0,
                estimator.estimatedPose().getTranslation().getDistance(expected.getTranslation()),
                0.05,
                "estimate is at " + estimator.estimatedPose());
    }

    @Test
    void frameCapturedBeforeAResetIsIgnored() {
        estimator.resetPose(OLD_POSE);
        addOdometry(0.0, 1.0);

        estimator.resetPose(NEW_POSE);
        addVision(0.95, OLD_POSE); // Before any odometry arrives after the reset
        addOdometry(1.0, 1.1);
        addVision(0.97, OLD_POSE); // And after

        assertEstimateNear(NEW_POSE);
    }

    @Test
    void frameCapturedAfterAResetStillCorrectsTheEstimate() {
        estimator.resetPose(OLD_POSE);
        addOdometry(0.0, 1.0);

        Pose2d actual = new Pose2d(2.5, 4.0, Rotation2d.ZERO);
        for (int i = 0; i < 10; i++) {
            addVision(0.5 + i * 0.04, actual);
        }

        assertEstimateNear(actual);
    }
}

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

package frc.lib.io.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.io.vision.CameraGeometry.Pixel;
import frc.lib.io.vision.CameraGeometry.Solution;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

class CameraGeometryTest {
    private static final CameraGeometry CAMERA = new CameraGeometry(1000.0, 1100.0, 640.0, 400.0);

    @Test
    void leftAndUpAreTheRightWayAround() {
        Pixel pixel = CAMERA.project(Pose3d.ZERO, new Translation3d(2.0, 0.2, 0.4));
        assertEquals(640.0 - 100.0, pixel.x(), 1e-9);
        assertEquals(400.0 - 220.0, pixel.y(), 1e-9);
    }

    @Test
    void findsTheCameraFromItsPicture() {
        Pose3d real = new Pose3d(new Translation3d(1.0, 2.0, 0.5), new Rotation3d(0.05, -0.3, 0.2));
        // Two squares in different places
        List<Translation3d> points = List.of(
                new Translation3d(4.0, 2.0, 1.0),
                new Translation3d(4.0, 2.2, 1.0),
                new Translation3d(4.0, 2.2, 1.2),
                new Translation3d(4.0, 2.0, 1.2),
                new Translation3d(4.3, 2.8, 1.0),
                new Translation3d(4.5, 2.8, 1.0),
                new Translation3d(4.5, 2.8, 1.2),
                new Translation3d(4.3, 2.8, 1.2));
        List<Pixel> pixels =
                points.stream().map(point -> CAMERA.project(real, point)).toList();
        Pose3d guess = new Pose3d(new Translation3d(0.7, 2.2, 0.3), new Rotation3d(0.0, -0.2, 0.3));

        Solution solution = CAMERA.solve(guess, points, pixels);
        assertEquals(0.0, solution.cameraPose().getTranslation().getDistance(real.getTranslation()), 1e-4);
        assertEquals(
                0.0,
                solution.cameraPose()
                        .getRotation()
                        .relativeTo(real.getRotation())
                        .getAngle(),
                1e-4);
        assertTrue(solution.errorPixels() < 0.01, "error is " + solution.errorPixels());
    }
}

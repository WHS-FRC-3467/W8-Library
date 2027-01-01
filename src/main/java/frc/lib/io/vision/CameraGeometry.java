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

import java.util.List;
import org.ejml.simple.SimpleMatrix;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.VecBuilder;

/**
 * The geometry of a simulated camera: where in its picture something appears, and where the camera must have been to
 * take a picture.
 *
 * <p>PhotonVision's simulation can do this too, but it needs OpenCV, which this project doesn't have. Lens distortion
 * is left out, because PhotonVision corrects it before calculating poses.
 *
 * @param focalX focal length in pixels, horizontally
 * @param focalY focal length in pixels, vertically
 * @param centerX pixels from the left to the middle of what the lens sees
 * @param centerY pixels from the top to the middle of what the lens sees
 */
record CameraGeometry(double focalX, double focalY, double centerX, double centerY) {
    private static final int MAX_STEPS = 15;
    /** Stop when a step is this small, in meters and radians. */
    private static final double SMALL_STEP = 1e-6;

    /** A position in the picture, in pixels from the top left corner. */
    record Pixel(double x, double y) {}

    /** A camera pose, and how far on average (RMS) the picture is from what that camera would see, in pixels. */
    record Solution(Pose3d cameraPose, double errorPixels) {}

    /** Returns where a point, which must be in front of the camera, appears in the picture. */
    Pixel project(Pose3d cameraPose, Translation3d point) {
        return project(toCamera(cameraPose, point));
    }

    private Pixel project(Translation3d inCamera) {
        // Cameras look along +x, with +y to the left and +z up. Pixels count to the right and down
        return new Pixel(
                centerX - focalX * inCamera.getY() / inCamera.getX(),
                centerY - focalY * inCamera.getZ() / inCamera.getX());
    }

    /** Returns where a point is as seen from the camera. */
    static Translation3d toCamera(Pose3d cameraPose, Translation3d point) {
        return point.minus(cameraPose.getTranslation())
                .rotateBy(cameraPose.getRotation().inverse());
    }

    /**
     * Finds the camera pose that fits a picture best, by moving a guess a little at a time until nothing gets better
     * (the Gauss-Newton method). This is what real vision software does too.
     *
     * @param guess where to start. There can be two poses that fit well, and this finds the closest one
     * @param points where some points are on the field, at least four
     * @param pixels where they are in the picture, in the same order
     */
    Solution solve(Pose3d guess, List<Translation3d> points, List<Pixel> pixels) {
        Pose3d pose = guess;
        for (int step = 0; step < MAX_STEPS; step++) {
            // How each pixel coordinate is off, and how it changes when the camera moves (3) or turns (3)
            SimpleMatrix errors = new SimpleMatrix(2 * points.size(), 1);
            SimpleMatrix changes = new SimpleMatrix(2 * points.size(), 6);
            for (int i = 0; i < points.size(); i++) {
                Translation3d p = toCamera(pose, points.get(i));
                Pixel expected = project(p);
                errors.set(2 * i, 0, pixels.get(i).x() - expected.x());
                errors.set(2 * i + 1, 0, pixels.get(i).y() - expected.y());
                double x = p.getX();
                setChanges(changes, 2 * i, p, focalX * p.getY() / (x * x), -focalX / x, 0.0);
                setChanges(changes, 2 * i + 1, p, focalY * p.getZ() / (x * x), 0.0, -focalY / x);
            }
            SimpleMatrix transposed = changes.transpose();
            // The small number keeps this solvable if two directions look almost the same
            SimpleMatrix move = transposed
                    .mult(changes)
                    .plus(SimpleMatrix.identity(6).scale(1e-6))
                    .solve(transposed.mult(errors));
            pose = pose.transformBy(new Transform3d(
                    new Translation3d(move.get(0), move.get(1), move.get(2)),
                    new Rotation3d(VecBuilder.fill(move.get(3), move.get(4), move.get(5)))));
            if (move.normF() < SMALL_STEP) {
                break;
            }
        }
        return new Solution(pose, errorOf(pose, points, pixels));
    }

    /**
     * Fills in how one pixel coordinate changes as the camera moves and turns.
     *
     * @param p the point as seen from the camera
     * @param dx how the coordinate changes as p moves along x; dy and dz likewise
     */
    private static void setChanges(SimpleMatrix changes, int row, Translation3d p, double dx, double dy, double dz) {
        // When the camera moves one way, the point moves the other way as seen from the camera
        changes.setRow(
                row,
                0,
                -dx,
                -dy,
                -dz,
                dy * p.getZ() - dz * p.getY(),
                dz * p.getX() - dx * p.getZ(),
                dx * p.getY() - dy * p.getX());
    }

    private double errorOf(Pose3d pose, List<Translation3d> points, List<Pixel> pixels) {
        double sum = 0.0;
        for (int i = 0; i < points.size(); i++) {
            Pixel expected = project(pose, points.get(i));
            sum += Math.pow(pixels.get(i).x() - expected.x(), 2)
                    + Math.pow(pixels.get(i).y() - expected.y(), 2);
        }
        return Math.sqrt(sum / points.size());
    }
}

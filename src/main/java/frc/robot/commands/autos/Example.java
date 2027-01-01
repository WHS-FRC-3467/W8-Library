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
package frc.robot.commands.autos;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import frc.lib.util.DriveToPoseBase;
import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import frc.robot.commands.autos.AutoUtil.AutoPoses;
import lombok.Getter;
import org.wpilib.command3.Command;

public class Example implements AutoUtil.Auto {

    // DriveToPose goes in straight lines, so there must be a pose at every corner around the field's obstacles
    private final AutoPoses poses = AutoPoses.of(
            AutoConstants.TRENCH_START,
            AutoConstants.TRENCH_END,
            AutoConstants.BUMP_START,
            AutoConstants.BUMP_END,
            AutoConstants.SHOOT);

    @Getter
    private final String name;

    private final boolean isMirrored;

    public Example(String name, boolean isMirrored) {
        this.isMirrored = isMirrored;
        this.name = name;
    }

    @Override
    public AutoPoses getPoses() {
        return AutoUtil.flipPoses(poses, isMirrored);
    }

    @Override
    public Command create(AutoUtil.AutoCtx ctx) {
        DriveToPoseBase controller = ctx.driveToPose();

        return Command.noRequirements(c -> {
                    var poses = getPoses(); // Important that this is evaluated in the command body so it's run on the
                    // correct alliance no matter what

                    // Slow enough that the wheels don't slip, which would make the robot lose track of its position
                    DriveToPoseConfig careful = AutoConstants.DEFAULT_DRIVE_TO_POSE_CONFIG.toBuilder()
                            .linearTolerance(Meters.of(0.1))
                            .angularTolerance(Degrees.of(5.0))
                            .maxLinearVelocity(MetersPerSecond.of(2.5))
                            .maxLinearAcceleration(MetersPerSecondPerSecond.of(3.0))
                            .maxAngularVelocity(RotationsPerSecond.of(0.75))
                            .maxAngularAcceleration(RotationsPerSecondPerSecond.of(1.5))
                            .build();
                    // For poses on the way, which don't need to be reached exactly
                    DriveToPoseConfig passing =
                            careful.toBuilder().linearTolerance(Meters.of(0.25)).build();

                    // Waits for each DtP command to complete before moving on
                    c.await(controller.driveToPose(poses.get(1), passing)); // Out through the trench
                    c.await(controller.driveToPose(poses.get(2), careful)); // Lines up with the bump
                    c.await(controller.driveToPose(poses.get(3), passing)); // Back over the bump
                    c.await(controller.driveToPose(poses.get(4), careful));
                })
                .named(name);
    }
}

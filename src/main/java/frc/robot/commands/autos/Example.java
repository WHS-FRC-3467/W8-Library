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

import frc.robot.commands.DriveToPose;
import frc.robot.commands.autos.AutoUtil.AutoPoses;
import frc.robot.subsystems.drive.DriveConstants;
import lombok.Getter;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Rotation2d;

public class Example implements AutoUtil.Auto {

    private final AutoPoses poses =
            AutoPoses.of(AutoConstants.TRENCH_START, AutoConstants.BUMP_END, AutoConstants.SHOOT);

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
        DriveToPose controller = ctx.driveToPose();

        return Command.noRequirements(c -> {
                    // Important that this is evaluated in the command body so it's run on the
                    // correct alliance no matter what
                    var poses = getPoses();

                    // Angle between pose 1 and 2, for a curved entry between them
                    Rotation2d entry = poses.get(2)
                            .getTranslation()
                            .minus(poses.get(1).getTranslation())
                            .getAngle()
                            .get();

                    // Waits for a DtP command with the default configuration to complete before moving on
                    c.await(controller.driveToPose(
                            "FirstPath",
                            poses.get(1),
                            DriveConstants.kSpeedAt12Volts,
                            new DriveToPose.EntryAngle(
                                    AutoConstants.defaultDriveToPoseConfig().linearTolerance(), entry)));
                    // Creates a DtP command that stops at the pose, then waits for it to complete
                    c.await(controller.driveToPose("SecondPath", poses.get(2)));
                })
                .named(name);
    }
}

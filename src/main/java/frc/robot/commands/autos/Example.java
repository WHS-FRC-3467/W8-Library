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

import static org.wpilib.units.Units.Meters;

import frc.lib.util.DriveToPoseBase;
import frc.robot.commands.DriveToPose;
import java.util.List;
import lombok.Getter;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

public class Example implements AutoUtil.Auto {

    private List<Pose2d> poses = List.of(AutoConstants.TRENCH_START, AutoConstants.BUMP_END, AutoConstants.SHOOT);

    @Getter
    private final String name;

    private final boolean isMirrored;

    public Example(String name, boolean isMirrored) {
        this.isMirrored = isMirrored;
        this.name = name;
    }

    @Override
    public List<Pose2d> getPoses() {
        return AutoUtil.flipPoses(poses, isMirrored);
    }

    @Override
    public Command create(AutoUtil.AutoCtx ctx) {
        DriveToPoseBase controller = new DriveToPose(ctx.drive(), AutoConstants.DEFAULT_DRIVE_TO_POSE_CONFIG);

        return Command.noRequirements(c -> {
                    var poses = getPoses();
                    c.await(controller.driveToPose(poses.get(1)));
                    c.await(controller.driveToPose(
                            poses.get(2),
                            AutoConstants.DEFAULT_DRIVE_TO_POSE_CONFIG.toBuilder()
                                    .linearTolerance(Meters.of(1.0))
                                    .build()));
                })
                .named(name);
    }
}

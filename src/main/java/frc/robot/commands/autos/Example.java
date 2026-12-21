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

import frc.lib.util.AutoUtil;

import lombok.Getter;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

import java.util.List;

public class Example implements Auto {

    private List<Pose2d> poses =
            List.of(AutoConstants.TRENCH_START, AutoConstants.BUMP_END, AutoConstants.SHOOT);

    @Getter private final String name;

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
    public Command create(AutoCtx ctx) {

        return Command.noRequirements(
                        c -> {
                            var poses = getPoses();
                            c.await(ctx.driveToPose(poses.get(1)));
                            c.await(ctx.driveToPose(poses.get(2)));
                        })
                .named(name);
    }
}

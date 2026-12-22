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
import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import frc.robot.commands.DriveToPose;
import frc.robot.commands.autos.AutoUtil.AutoPoses;
import lombok.Getter;
import org.wpilib.command3.Command;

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
        DriveToPoseBase controller = new DriveToPose(ctx.drive(), AutoConstants.DEFAULT_DRIVE_TO_POSE_CONFIG);

        return Command.noRequirements(c -> {
                    var poses = getPoses(); // Important that this is evaluated in the command body so it's run on the
                    // correct alliance no matter what

                    // Creates an alternate configuration for use elsewhere, without clogging up the sequence to keep
                    // things easy to read
                    DriveToPoseConfig highToleranceConfig = AutoConstants.DEFAULT_DRIVE_TO_POSE_CONFIG.toBuilder()
                            .linearTolerance(Meters.of(1.0))
                            .build();

                    // Waits for a DtP command with the default configuration to complete before moving on
                    c.await(controller.driveToPose(poses.get(1)));
                    // Creates a DtP command with a modified configuration, then waits for it to complete
                    c.await(controller.driveToPose(poses.get(2), highToleranceConfig));
                })
                .named(name);
    }
}

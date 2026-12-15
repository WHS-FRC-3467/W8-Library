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

import frc.lib.util.AutoFactory.AutoCommand;
import frc.lib.util.AutoFactory.AutoFactoryCreator;

public class Example implements Auto {

    @Override
    public AutoCommand create(AutoFactoryCreator creator, AutoCtx ctx) {
        var factory = creator.config(config -> {
            config.canMirror = true;
            config.setStartPose(AutoConstants.TRENCH_START);
        });

        var bumpEnd = factory.createPose(AutoConstants.BUMP_END);
        var shoot = factory.createPose(AutoConstants.SHOOT);

        return factory.routine(routine -> {
            routine.await(bumpEnd);
            routine.await(shoot);
        });
    }
}

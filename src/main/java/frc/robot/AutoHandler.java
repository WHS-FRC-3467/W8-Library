/*
 * Copyright (C) 2025 Windham Windup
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

import frc.robot.commands.autos.AutoUtil;
import frc.robot.commands.autos.Example;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/** Encapsulates creation of auto choices, selection, and command provision */
public class AutoHandler {
    private final Selectable<AutoUtil.Auto> autoChooser = new Selectable<>();
    private final AutoUtil.AutoCtx autoContext;

    private Command selectedAutoCommand = null;
    private Pose2d selectedAutoStartPose = null;

    public void startAuto() {
        if (selectedAutoCommand != null && selectedAutoStartPose != null) {
            Scheduler.getDefault().schedule(selectedAutoCommand);
            GlobalPoseEstimator.getInstance().resetPose(selectedAutoStartPose);
        }
    }

    public void cancelAuto() {
        if (selectedAutoCommand != null) {
            Scheduler.getDefault().cancel(selectedAutoCommand);
        }
    }

    public AutoHandler(AutoUtil.AutoCtx autoContext) {
        this.autoContext = autoContext;

        addAutos();
        autoChooser.onChange(this::onChange);
        Tunables.publish("AutoOptions", autoChooser);
    }

    private void addAutos() {
        AutoUtil.addToChooser(autoChooser, new Example("ExampleLeft", false));
        AutoUtil.addToChooser(autoChooser, new Example("ExampleRight", true));
    }

    private void onChange(AutoUtil.Auto auto) {
        var poses = auto.getPoses();
        if (poses.size() <= 1) {
            return;
        }

        selectedAutoStartPose = poses.get(0);
        Logger.recordOutput("AutoPreview", poses.toArray(Pose2d[]::new));
        selectedAutoCommand = auto.create(autoContext);
    }
}

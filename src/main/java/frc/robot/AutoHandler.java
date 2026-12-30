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
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/** Encapsulates creation of auto choices, selection, and command provision */
public class AutoHandler {
    private final Selectable<AutoUtil.Auto> autoChooser = new Selectable<>();
    private final AutoUtil.AutoCtx autoContext;

    private AutoUtil.Auto selectedAuto = null;
    private Command selectedAutoCommand = null;

    private Optional<Alliance> lastAlliance = Optional.empty();

    /** Schedules the auto to run if an auto has been selected */
    public void startAuto() {
        if (selectedAuto != null) {
            if (selectedAutoCommand == null) {
                cacheAutoCommand();
            }

            GlobalPoseEstimator.getInstance().resetPose(selectedAuto.getPoses().first());
            Scheduler.getDefault().schedule(selectedAutoCommand);
        }
    }

    /** Cancels the auto if one is currently running */
    public void cancelAuto() {
        if (selectedAutoCommand != null) {
            Scheduler.getDefault().cancel(selectedAutoCommand);
        }
    }

    /** Call while disabled to keep the dashboard preview in sync with the current alliance. */
    public void prepare() {
        var alliance = MatchState.getAlliance();
        if (!alliance.equals(lastAlliance)) {
            lastAlliance = alliance;

            logPreview();
            cacheAutoCommand();
        }
    }

    public AutoHandler(AutoUtil.AutoCtx autoContext) {
        this.autoContext = autoContext;

        addAutos();
        autoChooser.onChange((name, auto) -> onChange(auto));

        Tunables.publish("AutoOptions", autoChooser);
    }

    private void addAutos() {
        AutoUtil.addToChooser(autoChooser, new Example("ExampleLeft", false));
        AutoUtil.addToChooser(autoChooser, new Example("ExampleRight", true));
    }

    private void onChange(AutoUtil.Auto auto) {
        selectedAuto = auto;

        cacheAutoCommand();
        logPreview();
    }

    private void logPreview() {
        if (selectedAuto == null) return;
        Logger.recordOutput("AutoPreview", selectedAuto.getPoses().toArray(Pose2d[]::new));
    }

    private void cacheAutoCommand() {
        if (selectedAuto == null) return;
        selectedAutoCommand = selectedAuto.create(autoContext);
    }
}

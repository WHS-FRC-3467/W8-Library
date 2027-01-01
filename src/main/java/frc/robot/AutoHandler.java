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

import frc.lib.physics.PhysicsWorld;
import frc.robot.commands.autos.AutoUtil;
import frc.robot.commands.autos.Example;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/** Encapsulates creation of auto choices, selection, and command provision */
public class AutoHandler {
    private final Selectable<AutoUtil.Auto> autoChooser = new Selectable<>();
    private final AutoUtil.AutoCtx autoContext;

    private AutoUtil.Auto selectedAuto = null;
    private Command selectedAutoCommand = null;

    private final Map<String, AutoUtil.Auto> autos = new LinkedHashMap<>();
    private Optional<Alliance> lastAlliance = Optional.empty();

    /** Schedules the auto to run if an auto has been selected */
    public void startAuto() {
        if (selectedAuto != null) {
            if (selectedAutoCommand == null) {
                cacheAutoCommand();
            }

            Pose2d startingPose = selectedAuto.getPoses().first();
            GlobalPoseEstimator.getInstance().resetPose(startingPose);
            // In a physics simulation, also put the robot there
            if (RobotBase.isSimulation()) {
                PhysicsWorld.active().ifPresent(world -> world.setRobotPose(startingPose));
            }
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
        addAuto(new Example("ExampleLeft", false));
        addAuto(new Example("ExampleRight", true));
    }

    private void addAuto(AutoUtil.Auto auto) {
        AutoUtil.addToChooser(autoChooser, auto);
        autos.put(auto.getName(), auto);
    }

    /** Returns the names of all autos, in the order they were added. */
    public List<String> getAutoNames() {
        return List.copyOf(autos.keySet());
    }

    /** Selects an auto without the dashboard, for testing. */
    public void select(String name) {
        onChange(autos.get(name));
    }

    /** Returns whether the auto is still running. */
    public boolean isAutoRunning() {
        return selectedAutoCommand != null && Scheduler.getDefault().isScheduledOrRunning(selectedAutoCommand);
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

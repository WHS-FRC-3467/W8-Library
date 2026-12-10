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
package frc.lib.util;

import static org.wpilib.units.Units.Minutes;

import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import lombok.NonNull;
import lombok.RequiredArgsConstructor;
import org.wpilib.command3.Command;
import org.wpilib.command3.ParallelGroupBuilder;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.units.measure.Time;

@RequiredArgsConstructor
public class AutoFactory {

    private sealed interface AutoCommand permits AutoPose, DirectCommand, ParallelCommand {}

    private non-sealed class AutoPose implements AutoCommand {
        DriveToPoseConfig config;

        AutoPose(DriveToPoseConfig config) {

            this.config = new DriveToPoseConfig(config);
        }

        Command getCommand() {
            var newConfig = new DriveToPoseConfig(config);
            newConfig.target = flipAllianceWise(newConfig.target);

            return Command.noRequirements(_ -> {}).named("");
            // driveToPoseFunction.get().driveToPose(newConfig);
        }
    }

    private record DirectCommand(Command command) implements AutoCommand {}

    private record ParallelCommand(Command command) implements AutoCommand {}

    private ArrayList<AutoCommand> commands = new ArrayList<>();
    private ArrayList<AutoCommand> loopCommands = null;
    private Optional<AutoFactory> flippedFactory = Optional.empty();

    private Optional<Pose2d> startPose = Optional.empty();

    @NonNull
    private String name;

    private final Supplier<DriveToPoseBase> driveToPoseFunction;

    @NonNull
    public DriveToPoseConfig driveToPoseConfig;

    /**
     * Adds a new pose to the auto
     *
     * @param pose The pose supplied to the DriveToPose
     * @param config the config for the DriveToPose
     */
    public void addPose(Pose2d pose, DriveToPoseConfig config) {
        if (startPose.isEmpty()) {
            startPose = Optional.of(pose);
            nameDirection();
            return;
        }

        flippedFactory.ifPresent(f -> {
            f.addPose(flipDirectionWise(pose), config);
        });
        config.target = pose;

        if (loopCommands != null) {

            this.loopCommands.add(new AutoPose(config));
        } else {
            this.commands.add(new AutoPose(config));
        }
    }
    /**
     * Adds a new pose to the auto along with a lambda which modifys the config relative to this point
     * @param pose
     * @param config
     */
    public void addPose(Pose2d pose, Consumer<DriveToPoseConfig> config) {
        DriveToPoseConfig defaultConfig = new DriveToPoseConfig(this.driveToPoseConfig);
        config.accept(defaultConfig);

        defaultConfig.target = pose;

        addPose(pose, defaultConfig);
    }

    public void addPose(Pose2d pose) {
        addPose(pose, driveToPoseConfig);
    }
    /**
     * Gets the start pose of the robot, given by the first pose supplied by the auto
     * @return
     */
    public Optional<Pose2d> getStartPose() {
        return startPose.map(pose -> flipAllianceWise(pose));
    }
    /**
     * Adds a new commnand to the list
     *
     * @param command The command to add
     */
    public void addCommand(Command command) {
        this.flippedFactory.ifPresent(f -> f.addCommand(command));
        if (this.loopCommands == null) this.commands.add(new DirectCommand(command));
        else loopCommands.add(new DirectCommand(command));
    }

    public void addParallelCommand(Command command) {
        this.flippedFactory.ifPresent(f -> f.addParallelCommand(command));
        if (this.loopCommands == null) this.commands.add(new ParallelCommand(command));
        else loopCommands.add(new ParallelCommand(command));
    }

    /**
     * Runs a command asynchronously after a certain duration
     *
     * @param time The duration before the command is run
     * @param command the command to add
     */
    public void addDelayedCommand(Time time, Command command) {
        addParallelCommand(Command.noRequirements(c -> {
                    c.wait(time);
                    c.await(command);
                })
                .named(this.name + command.name()));
    }
    /** Begins looping all commands after this */
    public void beginLoop() {
        loopCommands = new ArrayList<>();
        this.flippedFactory.ifPresent(f -> f.loopCommands = new ArrayList<>());
    }

    /** Changes the name and the flipped name based upon the starting position of the robot */
    private void nameDirection() {
        if (startPose.isEmpty() || flippedFactory.isEmpty() || name.contains("Left") || name.contains("Right")) return;
        if (startPose.get().getX() < 0.0) {
            name += "Left";
            flippedFactory.get().name += "Right";
        } else {
            name += "Right";
            flippedFactory.get().name += "Left";
        }
    }
    /**
     * Flips the robot relative to the current alliance, should be called only when the dashboard value is selected
     * @param pose
     * @return
     */
    private Pose2d flipAllianceWise(Pose2d pose) {
        return pose.rotateAround(
                Translation2d.ZERO,
                MatchState.getAlliance()
                        .map(alliance -> alliance == Alliance.BLUE ? Rotation2d.k180deg : Rotation2d.ZERO)
                        .orElse(Rotation2d.ZERO));
    }
    /**
     * Flips the robot pose along the x axis
     * @param pose
     * @return
     */
    private Pose2d flipDirectionWise(Pose2d pose) {
        return new Pose2d(
                pose.getX(),
                -pose.getY(),
                pose.getRotation().plus(pose.getRotation().times(-2.0)));
    }

    /**
     * Creates a new AutoFactory which has the same target poses as the parent Only flipped across
     * the Y axis
     */
    public void makeEgocentric() {
        flippedFactory = Optional.of(new AutoFactory(name, driveToPoseFunction, driveToPoseConfig));
        flippedFactory.get().commands = commands.stream()
                .map(c -> {
                    if (c instanceof AutoPose autoPose) {
                        autoPose.config.target = flipDirectionWise(autoPose.config.target);
                        c = new AutoPose(autoPose.config);
                    }
                    return c;
                })
                .collect(Collectors.toCollection(ArrayList::new));
        nameDirection();
    }

    /**
     * Steps through every goal pose and command and adds each to a sequential command
     *
     * @return The Command sequence
     */
    public Command getCommand() {
        var commandsOut = new ArrayList<>(commands);
        if (loopCommands != null) {
            Command loopCommand = getCommand(loopCommands);
            commandsOut.add(new DirectCommand(Command.noRequirements(c -> {
                        while (RobotState.isAutonomous()) {
                            c.await(loopCommand);
                            c.yield();
                        }
                    })
                    .named(name + "Loop")));
        }
        return getCommand(commandsOut);
    }
    /**
     * Translates a list of AutoCommands into a singular Command sequence
     * @param commands
     * @return
     */
    private Command getCommand(List<AutoCommand> commands) {

        ArrayList<Command> masterCommands = new ArrayList<>();
        ArrayList<Command> currentCommands = new ArrayList<>();
        ParallelGroupBuilder parallelGroupBuilder = null;
        for (var command : commands) {

            switch (command) {
                case DirectCommand(Command cmd) -> currentCommands.add(cmd);
                case AutoPose pose -> currentCommands.add(pose.getCommand());
                case ParallelCommand(Command cmd) -> {
                    if (parallelGroupBuilder != null) {
                        masterCommands.add(parallelGroupBuilder
                                .requiring(currentCommands.toArray(Command[]::new))
                                .withAutomaticName()
                                .withTimeout(Minutes.of(2.0)));
                        parallelGroupBuilder = null;
                        currentCommands.clear();
                        continue;
                    }
                    parallelGroupBuilder = new ParallelGroupBuilder().optional(cmd);
                }
            }
        }
        if (parallelGroupBuilder != null) {
            masterCommands.add(parallelGroupBuilder
                    .requiring(currentCommands.toArray(Command[]::new))
                    .withAutomaticName()
                    .withTimeout(Minutes.of(2.0)));

            System.out.println(parallelGroupBuilder.toString());
            parallelGroupBuilder = null;
            currentCommands.clear();
        }

        masterCommands.addAll(currentCommands);

        return Command.sequence(masterCommands.toArray(Command[]::new)).withAutomaticName();
    }

    /**
     * Adds the factory to a Key Value pair networktables structure
     *
     * @param select The NT selectable which selects an AutoFactory
     */
    public void addSelectable(Selectable<AutoFactory> select) {
        select.add(name, this);
        flippedFactory.ifPresent(f -> f.addSelectable(select));
    }

    /** Adds the auto to a preview field */
    public void displayPath(Field2d field) {
        var list = new ArrayList<>(
                Stream.concat(commands.stream(), loopCommands == null ? Stream.empty() : loopCommands.stream())
                        .filter(f -> f instanceof AutoPose)
                        .map(f -> {
                            Pose2d pose = ((AutoPose) f).config.target;
                            return flipAllianceWise(pose);
                        })
                        .toList());

        list.addFirst(startPose.map(pose -> flipAllianceWise(pose)).orElse(new Pose2d()));
        field.getRobotObject().setPoses(list);
    }
}

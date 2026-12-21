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

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import frc.lib.util.AutoUtil;
import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import frc.lib.util.GamePieceVisualizer;
import frc.lib.util.PowerProfiler;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.autos.Auto;
import frc.robot.commands.autos.AutoCtx;
import frc.robot.commands.autos.Example;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerConstants;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.intake.IntakeSuperstructureConstants;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructureConstants;
import frc.robot.subsystems.tower.Tower;
import frc.robot.subsystems.tower.TowerConstants;
import frc.robot.subsystems.vision.VisionConstants;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
@SuppressWarnings("unused")
public class RobotContainer {
    private final GlobalPoseEstimator robotState = GlobalPoseEstimator.getInstance();
    private final PowerProfiler powerProfiler = PowerProfiler.getInstance();
    private final Selectable<Auto> autoChooser = new Selectable<>();
    public Command autoCommand = null;
    public Pose2d startPose = null;
    @AutoLogOutput private boolean autoIsOk = false;

    // Subsystems
    public final Drive drive;
    private final Indexer indexer;
    private final IntakeSuperstructure intake;
    private final ShooterSuperstructure shooter;
    private final Tower tower;

    // Controller
    private final CommandXboxController controller = new CommandXboxController(0);

    /** The container for the robot. Contains subsystems, IO devices, and commands. */
    public RobotContainer() {
        drive = DriveConstants.get();
        indexer = IndexerConstants.get();
        intake = IntakeSuperstructureConstants.get();
        shooter = ShooterSuperstructureConstants.get();
        tower = TowerConstants.get();
        VisionConstants.create();

        // Configure the button bindings
        configureButtonBindings();

        // Register mechanisms and generic power channels with the power profiler for logging
        //  registerMechanismsAndGenerics();

        Tunables.publish("AutoOptions", autoChooser);

        AutoCtx ctx =
                new AutoCtx(
                        drive,
                        indexer,
                        intake,
                        shooter,
                        tower,
                        new DriveToPoseConfig(
                                new Pose2d(),
                                Meters.of(0.2),
                                Degrees.of(90.0),
                                DriveConstants.kSpeedAt12Volts,
                                RotationsPerSecond.of(3.0),
                                MetersPerSecondPerSecond.of(10.0),
                                RotationsPerSecondPerSecond.of(20.0)));

        AutoUtil.addToChooser(autoChooser, new Example("ExampleLeft", false));
        AutoUtil.addToChooser(autoChooser, new Example("ExampleRight", true));
        autoChooser.onChange(auto -> {
            var poses = auto.getPoses();
            if (poses.size() > 1) startPose = poses.get(0);
            else return;

            Logger.recordOutput("AutoPreview", poses.toArray(Pose2d[]::new));
            autoCommand = auto.create(ctx);
            autoIsOk = true;
        });

        GamePieceVisualizer algae =
                new GamePieceVisualizer(
                        "Algae", new Pose3d(new Translation3d(3, 3, 1), new Rotation3d(0, 0, 0)));
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by
     * instantiating a {@link GenericHID} or one of its subclasses ({@link
     * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then passing it to a
     * {@link org.wpilib.command2.button.JoystickButton}.
     */
    private void configureButtonBindings() {
        drive.setDefaultCommand(
                DriveCommands.joystickDrive(
                        drive,
                        () -> -controller.getLeftY(),
                        () -> -controller.getLeftX(),
                        () -> -controller.getRightX()));
    }

    /** Register all of the subsystems' mechanisms and generic power channels. */
    private void registerMechanismsAndGenerics() {
        powerProfiler.setLoopPeriod(Constants.LOOP_PERIOD);
        drive.registerModules(powerProfiler);
    }
}

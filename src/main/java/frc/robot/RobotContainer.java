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

import frc.lib.util.AutoFactory;
import frc.lib.util.GamePieceVisualizer;
import frc.lib.util.PowerProfiler;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.autos.Auto.AutoCtx;
import frc.robot.commands.autos.AutoConstants;
import frc.robot.commands.autos.AutoUtil;
import frc.robot.commands.autos.B;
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
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.smartdashboard.Field2d;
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
    private final Selectable<AutoFactory> autoChooser = new Selectable<>();
    private final Field2d autoPreview = new Field2d();
    public Command autoCommand = null;
    public Pose2d startPose = AutoConstants.TRENCH_START;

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

        AutoUtil.createAutos(
                List.of(new B(), new Example()),
                autoChooser,
                autoPreview,
                new AutoCtx(drive, indexer, intake, shooter, tower));
        Tunables.publish("AutoOptions", autoChooser);
        Tunables.publish("AutoPreview", autoPreview);
        autoChooser.onChange(a -> {
            a.displayPath(autoPreview);
            autoCommand = a.getCommand();
            a.getStartPose().ifPresent(pose -> startPose = pose);
        });

        GamePieceVisualizer algae =
                new GamePieceVisualizer("Algae", new Pose3d(new Translation3d(3, 3, 1), new Rotation3d(0, 0, 0)));
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by
     * instantiating a {@link GenericHID} or one of its subclasses ({@link
     * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then passing it to a
     * {@link org.wpilib.command2.button.JoystickButton}.
     */
    private void configureButtonBindings() {
        drive.setDefaultCommand(DriveCommands.joystickDrive(
                drive, () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> -controller.getRightX()));
    }

    /** Register all of the subsystems' mechanisms and generic power channels. */
    private void registerMechanismsAndGenerics() {
        powerProfiler.setLoopPeriod(Constants.LOOP_PERIOD);
        drive.registerModules(powerProfiler);
    }
}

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

import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import frc.lib.util.BatteryModel;
import frc.lib.util.PowerProfiler;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants;
import java.util.Optional;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.power.PowerDistribution;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
    /** Where vendor logs are staged on the robot before AdvantageKit copies them into its own log. */
    private static final String VENDOR_LOG_DIRECTORY = "/home/systemcore/logs/";

    private final PowerProfiler powerProfiler = PowerProfiler.getInstance();
    private final RobotContainer robotContainer;
    // Only present when simulating with -Pphysics
    private final Optional<PhysicsSim> physicsSim;

    public Robot() {
        super(Constants.LOOP_PERIOD.in(Seconds));

        // Record metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        switch (BuildConstants.DIRTY) {
            case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
            case 1 -> Logger.recordMetadata("GitDirty", "Uncomitted changes");
            default -> Logger.recordMetadata("GitDirty", "Unknown");
        }

        // Set up data receivers & replay source
        switch (Constants.CURRENT_MODE) {
            case REAL -> {
                // Running on a real robot, log to a USB stick ("/U/logs")
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
            }

            case SIM -> {
                // Running a physics simulator, log to NT
                Logger.addDataReceiver(new NT4Publisher());
            }

            case REPLAY -> {
                // Replaying a log, set up replay source
                setUseTiming(false); // Run as fast as possible
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
            }
        }

        // Log the current of every PDH channel. This must be set up in every mode so that it replays.
        Logger.enablePowerDistributionLogging(new PowerDistribution(
                Ports.pdh.canPort().orElseThrow(), Ports.pdh.id(), PowerDistribution.ModuleType.REV));

        // Copy Phoenix's own log into ours, so each match has a single log file
        if (Constants.CURRENT_MODE == Mode.REAL) {
            Logger.setVendorLogDirectory(VENDOR_LOG_DIRECTORY);
        }

        // Start AdvantageKit logger
        Logger.start();

        // Vendor loggers must start after AdvantageKit's, and write to the directory it watches
        if (Constants.CURRENT_MODE == Mode.REAL) {
            SignalLogger.setPath(VENDOR_LOG_DIRECTORY);
            SignalLogger.start();
        }

        // Check for valid swerve config
        var modules = new SwerveModuleConstants[] {
            TunerConstants.FrontLeft, TunerConstants.FrontRight, TunerConstants.BackLeft, TunerConstants.BackRight
        };
        for (var constants : modules) {
            if (constants.DriveMotorType != DriveMotorArrangement.TalonFX_Integrated_KrakenX60
                    || (constants.SteerMotorType != SteerMotorArrangement.TalonFX_Integrated_KrakenX60
                            && constants.SteerMotorType != SteerMotorArrangement.TalonFX_Integrated_KrakenX44)) {
                throw new RuntimeException("You are using an unsupported swerve configuration");
            }
        }

        // Must exist before any motors do
        physicsSim = Constants.CURRENT_MODE == Mode.SIM ? PhysicsSim.createIfRequested() : Optional.empty();

        // Instantiate our RobotContainer. This will perform all our button bindings,
        // and put our autonomous chooser on the dashboard.
        robotContainer = new RobotContainer();

        physicsSim.ifPresent(sim -> {
            GlobalPoseEstimator.getInstance().resetPose(PhysicsSim.CLEAR_PLACE);
            sim.start(PhysicsSim.CLEAR_PLACE);
        });
    }

    /** This function is called periodically during all modes. */
    @Override
    public void robotPeriodic() {
        // Optionally switch the thread to high priority to improve loop
        // timing (see the template project documentation for details)
        // Threads.setCurrentThreadPriority(true, 99);

        // Runs the Scheduler. This is responsible for polling buttons, adding
        // newly-scheduled commands, running already-scheduled commands, removing
        // finished or interrupted commands, and running subsystem periodic() methods.
        // This must be called from the robot's periodic block in order for anything in
        // the Command-based framework to work.
        Scheduler.getDefault().run();

        // Simulate the loaded battery voltage after all subsystems have contributed their current
        // draws. Physics has its own battery.
        if (Constants.CURRENT_MODE == Mode.SIM && physicsSim.isEmpty()) {
            BatteryModel.setSimulatedBatteryLoadedVoltage();
        }

        // Update the robot's power profiler
        powerProfiler.periodicAfterScheduler();

        // Return to non-RT thread priority (do not modify the first argument)
        // Threads.setCurrentThreadPriority(false, 10);
    }

    /** This function is called once when the robot is disabled. */
    @Override
    public void disabledStart() {}

    /** This function is called periodically when disabled. */
    @Override
    public void disabledPeriodic() {
        robotContainer.getAutoHandler().prepare();
    }

    /**
     * This autonomous runs the autonomous command selected by your {@link RobotContainer} class.
     */
    @Override
    public void autonomousStart() {
        robotContainer.getAutoHandler().startAuto();
    }

    /** This function is called periodically during autonomous. */
    @Override
    public void autonomousPeriodic() {}

    /** This function is called once when teleop is enabled. */
    @Override
    public void teleopStart() {
        robotContainer.getAutoHandler().cancelAuto();
    }

    /** This function is called periodically during operator control. */
    @Override
    public void teleopPeriodic() {}

    /** This function is called once when test mode is enabled. */
    @Override
    public void utilityStart() {}

    /** This function is called periodically during test mode. */
    @Override
    public void utilityPeriodic() {}

    /** This function is called once when the robot is first started up. */
    @Override
    public void simulationStart() {}

    /** This function is called periodically whilst in simulation. */
    @Override
    public void simulationPeriodic() {
        physicsSim.ifPresent(PhysicsSim::log);
    }
}

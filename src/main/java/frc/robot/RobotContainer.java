// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPLTVController;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.DifferentialDrive;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.ShooterWheel;

public class RobotContainer {
    // Initialize SubSystems
    private final DifferentialDrive drivetrain = new DifferentialDrive(
            Constants.lfDriveMotorID,
            Constants.lrDriveMotorID,
            Constants.rfDriveMotorID,
            Constants.rrDriveMotorID,
            Constants.driveTrackWidth,
            Constants.driveWheelDiameter,
            Constants.driveGearRatio);

    private final ShooterWheel shooter = new ShooterWheel(
            Constants.shooterMotorID,
            Constants.shooterGearRatio);

    private final Indexer indexer = new Indexer(
            Constants.indexerMotorID);

    // Initialize Driver controls
    private final CommandXboxController driveCtrl = new CommandXboxController(0);

    // Initialize Dashboard elements
    private final SendableChooser<Command> autoChooser;

    // Initialize helper variables
    private final MutLinearVelocity lVel = MetersPerSecond.mutable(0);
    private final MutLinearVelocity rVel = MetersPerSecond.mutable(0);

    /**
     * Constructor. Initializes Path Planner and control bindings
     */
    public RobotContainer() {
        configurePathPlanner();

        // Initialize AutoChooser
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData(autoChooser);

        configureBindings();
    }

    /**
     * Configures the Path Planner system
     */
    public void configurePathPlanner() {
        // Load configuration
        RobotConfig config = null;

        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
        }

        // Initialize PathPlanner
        AutoBuilder.configure(
                drivetrain::getPose,
                drivetrain::resetPose,
                drivetrain::getChassisSpeeds,
                (speeds, feedforwards) -> drivetrain.setSpeeds(speeds),
                new PPLTVController(0.02),
                config,
                RobotContainer::isRedAlliance,
                drivetrain);

        // Add named commands
        NamedCommands.registerCommand("Trench Voltage Shot", shooter.setVoltageCmd(Constants.trenchShotVolt));
        NamedCommands.registerCommand("Hub Voltage Shot", shooter.setVoltageCmd(Constants.hubShotVolt));
        NamedCommands.registerCommand("Intake", intakeCmd());
        NamedCommands.registerCommand("Feed Shooter", indexer.setVoltageCmd(Constants.indexerShootVolt));
    }

    /**
     * Maps the controller command bindings
     */
    private void configureBindings() {
        // Set the defaults drivetrain command to tank drive controls on the driver
        // controller
        drivetrain.setDefaultCommand(
                drivetrain.setSpeedCmd(
                        () -> lVel.mut_replace(Constants.maxDriveVel)
                                .mut_times(MathUtil.applyDeadband(driveCtrl.getLeftY(), .1)),
                        () -> rVel.mut_replace(Constants.maxDriveVel)
                                .mut_times(MathUtil.applyDeadband(driveCtrl.getRightY(), .1))));

        driveCtrl.leftTrigger().whileTrue(shooter.setVoltageCmd(Constants.hubShotVolt));
        driveCtrl.leftBumper().whileTrue(shooter.setVoltageCmd(Constants.trenchShotVolt));
        driveCtrl.rightTrigger().whileTrue(intakeCmd());
        driveCtrl.rightBumper().whileTrue(indexer.setVoltageCmd(Constants.indexerShootVolt));
    }

    /**
     * Gets the chosen Auton
     * 
     * @return
     */
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    /**
     * Gets a command group to intake fuel
     * 
     * @return a command group to intake fuel
     */
    public Command intakeCmd() {
        return Commands.parallel(
                shooter.setVoltageCmd(Constants.shooterIntakeVolt),
                indexer.setVoltageCmd(Constants.indexerIntakeVolt));
    }

    /**
     * Gets a command group to shooter fuel with velocity control
     * @param vel   target velocity
     * @return  a command group to shooter fuel with velocity control
     */
    public Command hubShootCmd(AngularVelocity vel) {
        return Commands.parallel(
                shooter.setVelocityCmd(vel),
                indexer.autoIndexCmd(
                        Constants.indexerShootVolt,
                        () -> shooter.atTargetVel(Constants.shotVelTol)));

    }

    /**
     * Gets a command group to shooter fuel with velocity control
     * @param vel   target velocity
     * @return  a command group to shooter fuel with velocity control
     */
    public Command trenchShootCmd(AngularVelocity vel) {
        return Commands.parallel(
                shooter.setVelocityCmd(vel),
                indexer.autoIndexCmd(
                        Constants.indexerShootVolt,
                        () -> shooter.atTargetVel(Constants.shotVelTol)));

    }

    /**
     * Checks if the current alliance is red.
     * 
     * @return True if the current alliance is red, False if blue or not set
     */
    public static boolean isRedAlliance() {
        var alliance = DriverStation.getAlliance();
        return alliance.isPresent() ? alliance.get() == DriverStation.Alliance.Red : false;
    }
}

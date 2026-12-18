// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.command;

import first.robot.DriveConstants.SwerveModules;
import first.robot.subsystems.CANSwerveSubsystem;

import static first.robot.DriveConstants.MAX_DRIVE_SPEED;
import static first.robot.DriveConstants.MAX_ROTATION_SPEED;

import org.wpilib.command2.Command;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class Drive extends Command {
  /** Creates a new Drive. */
  private final CANSwerveSubsystem swerveSubsystem;
  private final XboxController driveController;

  public Drive(CANSwerveSubsystem swerveSubsystem, XboxController controller) {
    addRequirements(swerveSubsystem);
    this.swerveSubsystem = swerveSubsystem;
    driveController = controller;
    // Use addRequirements() here to declare subsystem dependencies.
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double lx = driveController.getLeftX();
    double ly = driveController.getLeftY();
    double rx = driveController.getRightX();

    Rotation2d lTheta = new Rotation2d(Math.atan2(ly,lx));
    double lDistance = Math.sqrt(Math.pow(lx, 2) + Math.pow(ly, 2));

    SwerveModuleVelocity frontLeftVelocity = new SwerveModuleVelocity(lDistance * MAX_DRIVE_SPEED, lTheta.times(MAX_ROTATION_SPEED));
    SwerveModuleVelocity frontRightVelocity = new SwerveModuleVelocity(lDistance * MAX_DRIVE_SPEED, lTheta.times(MAX_ROTATION_SPEED));
    SwerveModuleVelocity backLeftVelocity = new SwerveModuleVelocity(lDistance * MAX_DRIVE_SPEED, lTheta.times(MAX_ROTATION_SPEED));
    SwerveModuleVelocity backRightVelocity = new SwerveModuleVelocity(lDistance * MAX_DRIVE_SPEED, lTheta.times(MAX_ROTATION_SPEED));

    /*
    swerveSubsystem.setVelocity(SwerveModules.FRONT_LEFT, frontLeftVelocity);
    swerveSubsystem.setVelocity(SwerveModules.FRONT_RIGHT, frontRightVelocity);
    swerveSubsystem.setVelocity(SwerveModules.BACK_LEFT, backLeftVelocity);
    swerveSubsystem.setVelocity(SwerveModules.BACK_RIGHT, backRightVelocity);
    */
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

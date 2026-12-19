// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import static first.robot.DriveConstants.*;

import first.robot.DriveConstants;
import first.robot.DriveConstants.SwerveModules;
import first.robot.SwerveModule;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public class CANSwerveSubsystem extends SubsystemBase {
  public final Translation2d frontLeftPosition = new Translation2d(-SWERVE_OFFSET, SWERVE_OFFSET);
  public final Translation2d frontRightPosition = new Translation2d(SWERVE_OFFSET, SWERVE_OFFSET);
  public final Translation2d backLeftPosition = new Translation2d(-SWERVE_OFFSET, -SWERVE_OFFSET);
  public final Translation2d backRightPosition = new Translation2d(SWERVE_OFFSET, -SWERVE_OFFSET);

  public final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(frontLeftPosition, frontRightPosition, backLeftPosition, backRightPosition);

  private final SwerveModule frontLeft;
  private final SwerveModule frontRight;
  private final SwerveModule backLeft;
  private final SwerveModule backRight;
  
  public CANSwerveSubsystem() {
    frontLeft = new SwerveModule(FRONT_LEFT_DRIVE_CAN_ID, FRONT_LEFT_TURN_CAN_ID, 0, 0, 0, 0);
    frontRight = new SwerveModule(FRONT_RIGHT_DRIVE_CAN_ID, FRONT_RIGHT_TURN_CAN_ID, 0, 0, 0, 0);
    backLeft = new SwerveModule(BACK_LEFT_DRIVE_CAN_ID, BACK_LEFT_TURN_CAN_ID, 0, 0, 0, 0);
    backRight = new SwerveModule(BACK_RIGHT_DRIVE_CAN_ID, BACK_RIGHT_TURN_CAN_ID, 0, 0, 0, 0);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  private SwerveModule getModuleFromEnum(SwerveModules module) {
    switch (module) {
      case SwerveModules.FRONT_LEFT: return frontLeft;
      case SwerveModules.FRONT_RIGHT: return frontRight;
      case SwerveModules.BACK_LEFT: return backLeft;
      case SwerveModules.BACK_RIGHT: return backRight;
      default: return frontLeft; // unreachable condition, ignore
    }
  }

  private Translation2d getModuleTranslation2d(SwerveModules module) {
    switch (module) {
      case SwerveModules.FRONT_LEFT: return frontLeftPosition;
      case SwerveModules.FRONT_RIGHT: return frontRightPosition;
      case SwerveModules.BACK_LEFT: return backLeftPosition;
      case SwerveModules.BACK_RIGHT: return backRightPosition;
      default: return frontLeftPosition; // unreachable condition, ignore
    }
  }

  // gets the angle difference between a and b with the least absolute value
  private static double leastAngleDiff(Rotation2d a, Rotation2d b)
  {
    double diff = (b.getRadians() % 360.0) - (a.getDegrees() % 360.0);
  
    // convert from -360 to 360 to -180 to 180
    if (Math.abs(diff) > 180.0) { return -(Math.signum(diff) * 360.0) + diff; }
    else { return diff; }
  }

  // sets all modules to the same given power (-1 to 1) and direction
  public void translation(double power, Rotation2d direction) {
    SwerveModuleVelocity vector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, direction);
    frontLeft.setDesiredVelocity(vector);
    frontRight.setDesiredVelocity(vector);
    backLeft.setDesiredVelocity(vector);
    backRight.setDesiredVelocity(vector);
  }

  public void turnInPlace(double power) {
    // power: -1 to 1
    SwerveModuleVelocity flVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(135.0));
    SwerveModuleVelocity frVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(45.0));
    SwerveModuleVelocity blVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(-45.0));
    SwerveModuleVelocity brVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(-125.0));

    frontLeft.setDesiredVelocity(flVector);
    frontRight.setDesiredVelocity(frVector);
    backLeft.setDesiredVelocity(blVector);
    backRight.setDesiredVelocity(brVector);
  }

  public void translateTurn(double transPower, double rotPower, Rotation2d direction) {
    // transPower: power of translation, -1 to 1
    // rotPower: power of rotation, -1 to 1
    // direction: a Rotation2d obj

    // turn rotPower to an angle
    double turnAngle = rotPower * 45;

    // each module (front left, back left, front right, and back right) has a different threshold for the angle diff
    // between its current direction and the target direction ("direction" arg) at which it will have the turnAngle
    // added to its current direction rather than being subtracted.
    // that's 135*, 225*, 45*, and 315*, respectively - lower than the threshold means the module is in the back (and
    // turnAngle will be subtracted) and greater than the threshold means the module is in the front (and turnAngle
    // will be added).
    // i'm not sure why some are >= and others are just >. someone should take a look at that.
    frontLeft.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, new Rotation2d(
      direction.getDegrees() + (leastAngleDiff(direction, new Rotation2d(135.0)) >= 90.0 ? 1.0 : -1.0) * turnAngle
    )));
    backLeft.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, new Rotation2d(
      direction.getDegrees() + (leastAngleDiff(direction, new Rotation2d(225.0)) > 90.0 ? 1.0 : -1.0) * turnAngle
    )));
    frontRight.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, new Rotation2d(
      direction.getDegrees() + (leastAngleDiff(direction, new Rotation2d(45.0)) > 90.0 ? 1.0 : -1.0) * turnAngle
    )));
    backRight.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, new Rotation2d(
      direction.getDegrees() + (leastAngleDiff(direction, new Rotation2d(315.0)) >= 90.0 ? 1.0 : -1.0) * turnAngle
    )));
  }

  public SwerveModulePosition getPosition(SwerveModules module) {
    return getModuleFromEnum(module).getPosition();
  }

  public SwerveModuleVelocity getVelocity(SwerveModules module) {
    return getModuleFromEnum(module).getVelocity();
  }

  public void setVelocity(SwerveModules module, SwerveModuleVelocity velocity) {
    getModuleFromEnum(module).setDesiredVelocity(velocity);
  }
}

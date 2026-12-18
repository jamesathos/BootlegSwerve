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

  public final SwerveDriveKinematics swerveKinematics = new SwerveDriveKinematics(frontLeftPosition, frontRightPosition, backLeftPosition, backRightPosition);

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
  
  private static double closestAngle(Rotation2d a, Rotation2d b)
{
        // get direction
        double dir = (b.getRadians() % 360.0) - (a.getDegrees() % 360.0);

        // convert from -360 to 360 to -180 to 180
        if (Math.abs(dir) > 180.0)
        {
                dir = -(Math.signum(dir) * 360.0) + dir;
        }
        return dir;
}

  public void translation (double power, Rotation2d direction) {
    // power: -1 to 1
    // direction: a Rotation2d obj
    SwerveModuleVelocity vector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, direction);

    frontLeft.setDesiredVelocity(vector);
    frontRight.setDesiredVelocity(vector);
    backLeft.setDesiredVelocity(vector);
    backRight.setDesiredVelocity(vector);
    
  }

  public void turnInPlace (double power) {
    // power: -1 to 1
    SwerveModuleVelocity flVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(135));
    SwerveModuleVelocity frVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(45));
    SwerveModuleVelocity blVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(-45));
    SwerveModuleVelocity brVector = new SwerveModuleVelocity(power * MAX_DRIVE_SPEED, new Rotation2d(-125));

    frontLeft.setDesiredVelocity(flVector);
    frontRight.setDesiredVelocity(frVector);
    backLeft.setDesiredVelocity(blVector);
    backRight.setDesiredVelocity(brVector);
  }

  public void translateTurn (double transPower, double rotPower, Rotation2d direction ) {
    // transPower: power of translation, -1 to 1
    // rotPower: power of rotation, -1 to 1
    // direction: a Rotation2d obj

    Rotation2d flAngle;
    Rotation2d frAngle;
    Rotation2d blAngle;
    Rotation2d brAngle;

    //turn rotPower to an angle
    double turnAngle = rotPower * 45;

     // if the left front wheel is in the front
    if (closestAngle(direction, new Rotation2d(135.0)) >= 90.0)
    {
        flAngle = new Rotation2d(direction.getDegrees() + turnAngle);
    }
    // if it's in the back
    else
    {
        flAngle = new Rotation2d(direction.getDegrees() - turnAngle);
    }
    // if the left back wheel is in the front
    if (closestAngle(direction, new Rotation2d(225.0)) > 90.0)
    {
        blAngle = new Rotation2d(direction.getDegrees() + turnAngle);
    }
    // if it's in the back
    else
    {
        blAngle = new Rotation2d(direction.getDegrees() - turnAngle);
    }
    // if the right front wheel is in the front
    if (closestAngle(direction, new Rotation2d(45.0)) > 90.0)
    {
        frAngle = new Rotation2d(direction.getDegrees() + turnAngle);
    }
    // if it's in the back
    else
    {
        frAngle = new Rotation2d(direction.getDegrees() - turnAngle);
    }
    // if the right back wheel is in the front
    if (closestAngle(direction, new Rotation2d(315.0)) >= 90.0)
    {
        brAngle = new Rotation2d(direction.getDegrees() + turnAngle);
    }
    // if it's in the back
    else
    {
        brAngle = new Rotation2d(direction.getDegrees() + turnAngle);
    }

    frontLeft.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, flAngle));
    frontRight.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, frAngle));
    backLeft.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, blAngle));
    backRight.setDesiredVelocity(new SwerveModuleVelocity(transPower * MAX_DRIVE_SPEED, brAngle));

  }

  public SwerveModulePosition getPostion(SwerveModules module) {
    return getModuleFromEnum(module).getPosition();
  }
  public SwerveModuleVelocity getVelocity(SwerveModules module) {
    return getModuleFromEnum(module).getVelocity();
  }
  public void setVector(SwerveModules module, SwerveModuleVelocity vector) {
    getModuleFromEnum(module).setDesiredVelocity(vector);
  }

  public void setAdjustedVelocity(SwerveModules module, double angle, double strength, double rx) {
    // vel + omega * perpendicular distance to origin
    Translation2d pos = getModuleTranslation2d(module);
    double vx = Math.cos(angle) * strength;
    double vy = Math.sin(angle) * strength;
    //vx += 
  }
  
}

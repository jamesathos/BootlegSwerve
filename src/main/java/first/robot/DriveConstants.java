// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

/** Add your docs here. */
public final class DriveConstants {
    
        public static final int FRONT_LEFT_DRIVE_CAN_ID = 1;
        public static final int FRONT_LEFT_TURN_CAN_ID = 2;
        public static final int FRONT_RIGHT_DRIVE_CAN_ID = 3;
        public static final int FRONT_RIGHT_TURN_CAN_ID = 4;
        public static final int BACK_LEFT_DRIVE_CAN_ID = 5;
        public static final int BACK_LEFT_TURN_CAN_ID = 6;
        public static final int BACK_RIGHT_DRIVE_CAN_ID = 7;
        public static final int BACK_RIGHT_TURN_CAN_ID = 8;

        public static final double MAX_DRIVE_SPEED = 3; // 3 RPM
        public static final double MAX_ROTATION_SPEED = Math.PI; // 1/2 RPM

        public static final double SWERVE_OFFSET = Inches.of(10.25).in(Meters);

        public static final int DRIVE_MOTOR_CURRENT_LIMIT = 60;

        public static enum SwerveModules {
                FRONT_LEFT, FRONT_RIGHT,
                BACK_LEFT, BACK_RIGHT
        }
    
}

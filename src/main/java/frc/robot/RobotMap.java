// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;



import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

public final class RobotMap 
{

    public static class OI 
    {
        public static final int DRIVER_PORT = 0;
    }

    public static class Drivetrain
    {
        public static final Pose2d ZERO_POSITION = new Pose2d(new Translation2d(0.5, 0.5), new Rotation2d());

        public static final double Ks = 0.5;
        public static final double Kv = 0.3;
        public static final double Ka = 0.1;

        public static final double Kva = 0.005;

        public static final double HEIGHT = 0.30;
    }
    
    public static class Field
    {
        public static final double MIN_X = 0.4;
        public static final double MAX_X = 17.166860;
        public static final double MIN_Y = 0.316329;
        public static final double MAX_Y = 7.691325;
    }
}

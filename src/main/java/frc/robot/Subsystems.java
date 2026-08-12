package frc.robot;

import frc.robot.subsystems.Drivetrain;

public class Subsystems 
{
    public static Drivetrain drivetrain;
    
    
    public static void configureSubsystems ()
    {
        drivetrain = new Drivetrain();
    }
}

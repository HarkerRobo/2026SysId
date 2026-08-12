package frc.robot;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot 
{
    private Command autonomousCommand;

    public Robot() 
    {
        Subsystems.configureSubsystems();
        OI.configureBindings();

         // automatically saves log data for telemetry, driver station controls, and joystick presses
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog());
        SignalLogger.start();
    }

    @Override
    public void robotPeriodic()
    {
        CommandScheduler.getInstance().run();
        Telemetry.update();
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void autonomousInit() 
    {
        //autonomousCommand = OI.getAutonomousCommand();

        //if (autonomousCommand != null) autonomousCommand.schedule();
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() 
    {
        if (autonomousCommand != null) autonomousCommand.cancel();

        //OI.init();
    }

    @Override
    public void teleopPeriodic() 
    {
        //OI.periodic();
    }

    @Override
    public void testInit() 
    {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() 
    {}

    @Override
    public void simulationInit() 
    {}

    @Override
    public void simulationPeriodic() 
    {}
}

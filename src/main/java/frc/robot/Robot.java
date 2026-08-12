package frc.robot;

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
        autonomousCommand = OI.getAutonomousCommand();

        if (autonomousCommand != null) autonomousCommand.schedule();
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() 
    {
        if (autonomousCommand != null) autonomousCommand.cancel();

        OI.init();
    }

    @Override
    public void teleopPeriodic() 
    {
        OI.periodic();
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

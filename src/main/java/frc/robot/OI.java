package frc.robot;


import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Drivetrain;
import frc.robot.util.HSXboxController;

public class OI 
{

    private static HSXboxController driver = new HSXboxController(0);

    public static void configureBindings ()
    {
        //NetworkTable table = Telemetry.getTable().getSubTable("OI");
        //StructPublisher<Pose2d> desiredPoseTable = table.getStructTopic("Desired Pose", Pose2d.struct).publish();
        //StructPublisher<Pose2d> futurePoseTable = table.getStructTopic("Future Pose", Pose2d.struct).publish();
        Subsystems.drivetrain.setDefaultCommand(Subsystems.drivetrain.run(
            () ->
            {
                double desx = driver.getRightX();
                double desy = driver.getRightY();
                double desangle = Math.atan2(desy, desx);
                //desiredPoseTable.set(new Pose2d(
                //    new Translation2d(desx, desy).plus(Subsystems.drivetrain.getPose().getTranslation()),
                //    new Rotation2d(desangle)));

                
                double currangle = Subsystems.drivetrain.getPose().getRotation().getRadians();
                double currx = Math.cos(currangle);
                double curry = Math.sin(currangle);
                //futurePoseTable.set(new Pose2d(
                //    new Translation2d(currx, curry).plus(Subsystems.drivetrain.getPose().getTranslation()),
                //    Subsystems.drivetrain.getPose().getRotation()));

                double trueMagnitude = desx * currx + desy * curry;
                Subsystems.drivetrain.drive(trueMagnitude);
                double angleChange = desangle - currangle;
                while (angleChange > Math.PI) angleChange -= 2 * Math.PI;
                while (angleChange < -Math.PI) angleChange += 2 * Math.PI;
                if (desx * desx + desy * desy > 0.01) Subsystems.drivetrain.rotate(0.01 * angleChange);
                else Subsystems.drivetrain.rotate(0);
            }
        ));

        driver.button(1).onTrue(Subsystems.drivetrain.QUASISTATIC_FORWARD);
        driver.button(2).onTrue(Subsystems.drivetrain.QUASISTATIC_REVERSE);
        driver.button(3).onTrue(Subsystems.drivetrain.DYNAMIC_FORWARD);
        driver.button(4).onTrue(Subsystems.drivetrain.DYNAMIC_REVERSE);

    }
}

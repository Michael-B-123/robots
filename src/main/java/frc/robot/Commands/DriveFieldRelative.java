package frc.robot.Commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.Subsystems.Drivetrain;
import frc.robot.Utils;

public class DriveFieldRelative extends Command {
    private final Drivetrain swerve;
    private final CommandXboxController controller;

    public DriveFieldRelative(Drivetrain drive, CommandXboxController driveController) {
        swerve = drive;
        controller = driveController;
        addRequirements(swerve);
    }

    @Override
    public String getName() {
        return "DriveFieldRelative";
    }

    private static double shapeAxis(double value, double exponent) {
        return Math.copySign(Math.pow(Math.abs(value), exponent), value);
    }

    @Override
    public void execute() {
        if (!DriverStation.isTeleopEnabled()) {
            swerve.drive(new ChassisSpeeds());
            return;
        }

        double x = controller.getLeftX();
        double y = controller.getLeftY();
        double theta = controller.getRightX();

        SmartDashboard.putNumber("Raw Left X", x);
        SmartDashboard.putNumber("Raw Left Y", y);
        SmartDashboard.putNumber("Raw Right X(Theta)", theta);

        double linearMag = Math.hypot(x, y);
        if (linearMag < Constants.ControllerDeadband) {
            x = 0.0;
            y = 0.0;
        } else {
            double clampedMag = Math.min(1.0, linearMag);
            double shapedMag = Math.pow(clampedMag, Constants.Drivetrain.TranslationPow);
            x = (x / linearMag) * shapedMag;
            y = (y / linearMag) * shapedMag;
        }
        theta = shapeAxis(Utils.deadband(theta, Constants.ControllerDeadband), Constants.Drivetrain.RotationPow);

        double slowModeFactor = (controller.getLeftTriggerAxis() * Constants.Drivetrain.SlowFactor)
            + Constants.Drivetrain.SlowFactorOffset;

        double vx = -(y * Constants.AttainableMaxModuleSpeedMPS) / slowModeFactor;
        double vy = -(x * Constants.AttainableMaxModuleSpeedMPS) / slowModeFactor;
        double omega = -(theta * Constants.AttainableMaxRotationalVelocityRPS) / slowModeFactor;

        SmartDashboard.putNumber("vx", vx);
        SmartDashboard.putNumber("vy", vy);
        SmartDashboard.putNumber("omega", omega);

        swerve.driveFieldRelative(new ChassisSpeeds(vx, vy, omega));
    }
}

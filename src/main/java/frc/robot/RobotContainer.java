package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Subsystems.Blinkin;
import frc.robot.Subsystems.CANRange;
import frc.robot.Subsystems.Drivetrain;

public class RobotContainer {
    public final CommandXboxController driveController = new CommandXboxController(0);
    public final CommandXboxController coDriveController = new CommandXboxController(1);

    private final Trigger xButton = driveController.x();
    private final Trigger bButton = driveController.b();

    public final CANRange canRange = Constants.HAS_CANRANGE ? new CANRange() : null;
    public final Drivetrain drivetrain = RobotIdentity.isTestbed()
        ? null
        : new Drivetrain(Constants.Modules.createModuleArray(), driveController, canRange);
    public final Blinkin blinkin = RobotIdentity.isTestbed()
        ? null
        : new Blinkin(0, Constants.Blinkin.SolidColors.WHITE);

    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        configureBindings();

        if (drivetrain != null && AutoBuilder.isConfigured()) {
            autoChooser = AutoBuilder.buildAutoChooser();
        } else {
            autoChooser = new SendableChooser<>();
            autoChooser.setDefaultOption("None", Commands.none());
        }

        SmartDashboard.putData("Auto chooser", autoChooser);
        SmartDashboard.putString("Active Robot", RobotIdentity.getRobot().name());
        SmartDashboard.putData(CommandScheduler.getInstance());
    }

    private void configureBindings() {
        if (drivetrain == null) {
            return;
        }

        driveController.start().onTrue(Commands.runOnce(drivetrain::resetGyro).ignoringDisable(true));

        coDriveController.povUp().whileTrue(drivetrain.sysIdQuasistaticForward());
        coDriveController.povDown().whileTrue(drivetrain.sysIdQuasistaticReverse());
        coDriveController.povRight().whileTrue(drivetrain.sysIdDynamicForward());
        coDriveController.povLeft().whileTrue(drivetrain.sysIdDynamicReverse());

        if (RobotIdentity.isScrappy() || Constants.USE_TEST_FIELD) {
            xButton.whileTrue(drivetrain.aimAtTag(6, new Translation2d(-1, 0), Rotation2d.fromDegrees(-180)));
            bButton.whileTrue(drivetrain.aimAtTagPP(6, new Translation2d(-1, 0), Rotation2d.fromDegrees(-180)));
        }
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}

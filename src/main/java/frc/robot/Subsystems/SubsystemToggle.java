package frc.robot.Subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.BooleanSupplier;

public class SubsystemToggle implements BooleanSupplier {
    private final String dashboardKey;

    public SubsystemToggle(String name, Subsystem subsystem, boolean defaultEnabled) {
        this.dashboardKey = "Subsystems/" + name + " Enabled";
        SmartDashboard.putBoolean(dashboardKey, defaultEnabled);

        new Trigger(this).negate().whileTrue(
            Commands.idle(subsystem)
                .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                .ignoringDisable(true)
                .withName(name + " Disabled")
        );
    }

    @Override
    public boolean getAsBoolean() {
        return SmartDashboard.getBoolean(dashboardKey, true);
    }

    public Command gate(Command command) {
        return command.onlyWhile(this);
    }
}

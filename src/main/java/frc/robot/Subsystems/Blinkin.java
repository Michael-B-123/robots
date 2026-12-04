package frc.robot.Subsystems;

import edu.wpi.first.wpilibj.motorcontrol.PWMSparkMax;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.Blinkin.BlinkinPattern;

public class Blinkin extends SubsystemBase {
    private final PWMSparkMax blinkin;
    private final BlinkinPattern defaultColor;
    private BlinkinPattern currentColor;

    public Blinkin(int PWMslot, BlinkinPattern defaultColor) {
        this.defaultColor = defaultColor;
        blinkin = new PWMSparkMax(PWMslot);
        setDefaultColor();
    }

    public void setDefaultColor() {
        setColor(defaultColor);
    }

    public void setColor(BlinkinPattern color) {
        currentColor = color;
        blinkin.set(color.getValue());
        SmartDashboard.putString("Blinkin Color", currentColor.name());
    }

    public void turnOffLEDs() {
        setColor(Constants.Blinkin.SolidColors.BLACK);
    }
}

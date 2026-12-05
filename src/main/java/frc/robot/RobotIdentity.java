package frc.robot;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;

public enum RobotIdentity {
    SCRAPPY("03282B91"),
    MAIN_2026("MAIN_SERIAL_HERE"),
    TESTBED("TESTBED_SERIAL_HERE");

    public final String serialNumber;

    RobotIdentity(String serialNumber) {
        this.serialNumber = serialNumber;
    }

    private static RobotIdentity currentRobot = null;
    private static boolean usingFallback = false;
    private static final Alert fallbackAlert = new Alert(
        "Unknown roboRIO serial number — using fallback robot profile",
        AlertType.kWarning
    );

    public static RobotIdentity getRobot() {
        if (currentRobot != null) {
            return currentRobot;
        }

        if (RobotBase.isSimulation()) {
            currentRobot = Constants.Identity.SIMULATION_ROBOT;
            return currentRobot;
        }

        String serial = RobotController.getSerialNumber();
        System.out.println("[RobotIdentity] Detected roboRIO Serial: " + serial);

        for (RobotIdentity candidate : values()) {
            if (candidate.serialNumber.equalsIgnoreCase(serial)) {
                currentRobot = candidate;
                System.out.println("[RobotIdentity] Matched profile: " + candidate.name());
                return currentRobot;
            }
        }

        currentRobot = Constants.Identity.FALLBACK_ROBOT;
        usingFallback = true;
        fallbackAlert.setText("Unknown roboRIO serial '" + serial + "' — falling back to " + currentRobot.name());
        fallbackAlert.set(true);
        System.err.println("[RobotIdentity] WARNING: Unknown roboRIO serial '" + serial + "'. Falling back to " + currentRobot.name());
        return currentRobot;
    }

    public static boolean isFallback() {
        getRobot();
        return usingFallback;
    }

    public static boolean isScrappy() {
        return getRobot() == SCRAPPY;
    }

    public static boolean isMain() {
        return getRobot() == MAIN_2026;
    }

    public static boolean isTestbed() {
        return getRobot() == TESTBED;
    }
}

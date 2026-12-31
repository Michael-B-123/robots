package frc.robot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Subsystems.SimSparkMaxSwerveModule;
import frc.robot.Subsystems.SimTalonFXSwerveModule;
import frc.robot.Subsystems.SparkMaxSwerveModule;
import frc.robot.Subsystems.SwerveModule;
import frc.robot.Subsystems.TalonFXSwerveModule;
import java.util.List;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.ironmaple.simulation.motorsims.SimulatedBattery;

public final class Constants {

    // Isolated nested class so RobotIdentity.getRobot() can read defaults without triggering Constants.<clinit>
    public static final class Identity {
        public static final RobotIdentity SIMULATION_ROBOT = RobotIdentity.MAIN_2026;
        public static final RobotIdentity FALLBACK_ROBOT = RobotIdentity.MAIN_2026;
    }

    public static final double DutyCycleToVoltage = 12.0;
    public static final double ControllerDeadband = 0.15;

    // CTRE CAN Bus & Status Signal Update Frequencies (Hz)
    // Pigeon 2, Scrappy's CANrange, and Main's TalonFXs/CANcoders are on the CANivore ("*"); Scrappy's CANcoders are on the roboRIO CAN bus
    public static final CANBus RioCANBus = CANBus.roboRIO();
    public static final CANBus AnyCanivoreCANBus = new CANBus("*");
    public static final double OdometrySignalFrequencyHz = 250.0;
    public static final double RioOdometrySignalFrequencyHz = 100.0;
    public static final double TelemetrySignalFrequencyHz = 50.0;

    // Feature flags resolved by roboRIO serial number
    public static final boolean HAS_CANRANGE = RobotIdentity.isScrappy();
    public static final boolean USE_TEST_FIELD = false; // Set true when testing Tag 6 in shop

    // Chassis geometry in inches -> meters: Scrappy = 15.0" x 15.0" | Main 2026 = 18.16" deep x 25.25" wide
    public static final double WheelBase = RobotIdentity.isScrappy()
        ? Units.inchesToMeters(15.0)
        : Units.inchesToMeters(18.16);

    public static final double TrackWidth = RobotIdentity.isScrappy()
        ? Units.inchesToMeters(15.0)
        : Units.inchesToMeters(25.25);

    public static final Translation2d[] ModuleLocations = {
        new Translation2d(WheelBase / 2.0, TrackWidth / 2.0),   // Front Left  ++
        new Translation2d(WheelBase / 2.0, -TrackWidth / 2.0),  // Front Right +-
        new Translation2d(-WheelBase / 2.0, TrackWidth / 2.0),  // Rear Left   -+
        new Translation2d(-WheelBase / 2.0, -TrackWidth / 2.0)  // Rear Right  --
    };

    // Velocity constraints for swerve desaturation & open-loop scaling
    public static final double ScrappyMaxModuleSpeedMPS = 4.2;   // Below NEO 1.1 free speed (4.473 m/s @ 6.75:1)
    public static final double MainMaxModuleSpeedMPS = 5.45;     // ~90% of MK5n R3 Kraken X60 free speed
    public static final double DriveBaseRadius = ModuleLocations[0].getNorm();
    public static final double AttainableMaxModuleSpeedMPS = RobotIdentity.isScrappy()
        ? ScrappyMaxModuleSpeedMPS
        : MainMaxModuleSpeedMPS;
    public static final double AttainableMaxRotationalVelocityRPS = AttainableMaxModuleSpeedMPS / DriveBaseRadius;

    // Shared CAN IDs
    public static final int PigeonID = 13;

    // CANrange (Scrappy, on CANivore)
    public static final class CANRange {
        public static final int ID = 14;
        public static final double ProximityThreshold = 1.0;
        public static final double ProximityHysteresis = 0.01;
        public static final double ToCenterMeters = 0.25;
        public static final int MinSignalStrength = 2500;
    }

    public static final class Modules {
        // Set false to run pure PID + acceleration limit on steering profiles (kV = 0)
        public static final boolean USE_STEER_FEEDFORWARD = true;

        // Scrappy (SDS MK4i L2 + NEO 1.0 + 4" Colson wheels)
        public static final double ScrappyWheelDiameterMeters = Units.inchesToMeters(4.0);
        public static final double ScrappyWheelCircumferenceMeters = ScrappyWheelDiameterMeters * Math.PI;
        public static final double ScrappyDriveGearRatio = 1.0 / 6.75;
        public static final double ScrappyDrivePositionConversionFactor = ScrappyWheelCircumferenceMeters * ScrappyDriveGearRatio;
        public static final double ScrappyDriveVelocityConversionFactor = ScrappyDrivePositionConversionFactor / 60.0;

        // MK4i 150/7:1 azimuth reduction. Both position (rot) and velocity (RPM) use the exact gear ratio so
        // SPARK MAXMotion's native RPM-to-rotations integrator stays synchronized (no 60x mismatch).
        public static final double ScrappySteerGearRatio = 1.0 / (150.0 / 7.0);
        public static final double ScrappySteerPositionConversionFactor = ScrappySteerGearRatio; // mechanism rotations
        public static final double ScrappySteerVelocityConversionFactor = ScrappySteerGearRatio; // mechanism RPM

        public static final double ScrappySteerFreeSpeedRPM = 5676.0;
        public static final double ScrappySteerMaxMechanismRPM = ScrappySteerFreeSpeedRPM * ScrappySteerGearRatio; // ~264.88 RPM
        public static final double ScrappySteerKP = 6.0, ScrappySteerKI = 0, ScrappySteerKD = 0.06;
        // REVLib 2026 FeedForwardConfig.kV is in Volts per converted velocity unit (Volts / mechanism RPM)
        public static final double ScrappySteerKV = USE_STEER_FEEDFORWARD
            ? (DutyCycleToVoltage / ScrappySteerMaxMechanismRPM)
            : 0.0;
        public static final double ScrappyMaxMotionCruiseVelocityRPM = 250.0;
        public static final double ScrappyMaxMotionMaxAccelRPMPerSec = 7500.0; // ~125 rot/s^2
        public static final double ScrappyMaxMotionAllowedErrorRot = 0.005;

        // Approx drive feedforward from MapleSim SysId (neutral-zone integral OLS, R^2 = 0.986); re-run on real robot
        public static final double ScrappyDriveKS = 0.054;  // Volts
        public static final double ScrappyDriveKV = 2.791;  // Volts / (m/s)
        public static final double ScrappyDriveKA = 0.265;  // Volts / (m/s^2)

        // Main 2026 (SDS MK5n R3 + Kraken X60 drive / Kraken X44 steer + 4" Molded Spike wheels)
        public static final double MainWheelDiameterMeters = Units.inchesToMeters(4.0);
        public static final double MainWheelCircumferenceMeters = MainWheelDiameterMeters * Math.PI;
        public static final double MainDriveGearRatio = 1.0 / 5.27;
        public static final double MainDrivePositionConversionFactor = MainWheelCircumferenceMeters * MainDriveGearRatio;
        public static final double MainDriveSensorToMechanismRatio = 1.0 / MainDrivePositionConversionFactor;

        // MK5n azimuth reduction is 287/11:1 (~26.0909:1); CANcoder is on the 1:1 azimuth output shaft
        public static final double MainSteerRotorToSensorRatio = 287.0 / 11.0;
        public static final double MainSteerSensorToMechanismRatio = 1.0;
        public static final double MainSteerFreeSpeedRPS = 125.5;
        public static final double MainSteerMaxMechanismRPS = MainSteerFreeSpeedRPS / MainSteerRotorToSensorRatio; // ~4.81 rot/s

        public static final double MainSteerKP = 24.0, MainSteerKI = 0, MainSteerKD = 0.45;
        public static final double MainSteerKV = USE_STEER_FEEDFORWARD
            ? (DutyCycleToVoltage / MainSteerMaxMechanismRPS)
            : 0.0;
        public static final double MainMotionMagicCruiseVelocityRPS = 2.2;
        public static final double MainMotionMagicAccelerationRPS2 = 22.0;

        // Approx drive feedforward from MapleSim SysId (2512 samples, R^2 = 0.9999); re-run on real robot
        public static final double MainDriveKS = 0.031;  // Volts
        public static final double MainDriveKV = 2.260;  // Volts / (m/s)
        public static final double MainDriveKA = 0.277;  // Volts / (m/s^2)

        public static final double DriveMotorsLowSupplyCurrentLimit = 40;
        public static final double DriveMotorsHighSupplyCurrentLimit = 60;
        public static final double DriveMotorsHighSupplyCurrentSeconds = 1;
        public static final double SteerMotorsSupplyCurrentLimit = 20;

        // Shared Swerve CAN IDs
        public static final int FrontLeftDriveID  = 4, FrontLeftSteerID  = 5, FrontLeftEncoderID  = 6;
        public static final int FrontRightDriveID = 1, FrontRightSteerID = 2, FrontRightEncoderID = 3;
        public static final int RearLeftDriveID   = 7, RearLeftSteerID   = 8, RearLeftEncoderID   = 9;
        public static final int RearRightDriveID  = 10, RearRightSteerID = 11, RearRightEncoderID = 12;

        @FunctionalInterface
        private interface ModuleFactory {
            SwerveModule create(int driveID, int steerID, int encoderID);
        }

        public static SwerveModule[] createModuleArray() {
            ModuleFactory factory;
            if (RobotBase.isSimulation()) {
                factory = RobotIdentity.isScrappy()
                    ? SimSparkMaxSwerveModule::new
                    : SimTalonFXSwerveModule::new;
            } else {
                factory = RobotIdentity.isScrappy()
                    ? SparkMaxSwerveModule::new
                    : TalonFXSwerveModule::new;
            }
            return new SwerveModule[] {
                factory.create(FrontLeftDriveID, FrontLeftSteerID, FrontLeftEncoderID),
                factory.create(FrontRightDriveID, FrontRightSteerID, FrontRightEncoderID),
                factory.create(RearLeftDriveID, RearLeftSteerID, RearLeftEncoderID),
                factory.create(RearRightDriveID, RearRightSteerID, RearRightEncoderID)
            };
        }
    }

    public static final class Drivetrain {
        public static final double TranslationKP = 6.5;
        public static final double RotationKP = 5.5;
        // Damping only for manual driveToPose/aimAtTag controllers (PathPlanner keeps kD = 0)
        public static final double AimTranslationKD = RobotIdentity.isScrappy() ? 0.15 : 0.9;
        public static final double AimRotationKD = RobotIdentity.isScrappy() ? 0.15 : 0.3;

        public static final class Odometry {
            public static final double PositionStdDev = 0.1;
            public static final double AngleStdDev = 0.05;
        }

        public record CameraConfig(String name, Transform3d transform) {}

        public static final List<CameraConfig> Cameras = RobotIdentity.isScrappy()
            ? List.of(
                new CameraConfig("Front", new Transform3d(
                    new Translation3d(0.3175, 0, 0.23495),
                    new Rotation3d(0, 0, 0))),
                new CameraConfig("Left", new Transform3d(
                    new Translation3d(0.1524, 0.1778, 0.22225),
                    new Rotation3d(0, -0.610865, 0.785398))),
                new CameraConfig("Right", new Transform3d(
                    new Translation3d(0.1524, -0.1778, 0.22225),
                    new Rotation3d(0, -0.610865, -0.785398)))
            )
            : List.of(
                new CameraConfig("front", new Transform3d(
                    new Translation3d(0.0889, -0.00635, 0.47625),
                    new Rotation3d(0, 0, 0)))
            );

        public static final double AutoAimDeadband = 0.05;
        public static final double TeleportationFilterMeters = 5.0;

        public static final List<AprilTag> TestTags = List.of(
            new AprilTag(6, new Pose3d(
                new Translation3d(5, 5, 0.3),
                new Rotation3d(0, 0, Rotation2d.fromDegrees(180).getRadians())
            ))
        );

        public static final AprilTagFieldLayout FieldLayout = USE_TEST_FIELD
            ? new AprilTagFieldLayout(TestTags, 10, 10)
            : AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

        public static final Matrix<N3, N1> SingleTagStdDevs = USE_TEST_FIELD
            ? VecBuilder.fill(0.1, 0.1, 0.1)
            : VecBuilder.fill(0.1, 0.1, 999999);

        public static final Matrix<N3, N1> MultiTagStdDevs = VecBuilder.fill(0.05, 0.05, 0.8);

        public static final double TranslationPow = 3;
        public static final double RotationPow = 3;

        public static final double SlowFactor = 3;
        public static final double SlowFactorOffset = 1;

        // PathPlanner RobotConfigs (rough MOI formula: I = (1/12) * m * (L^2 + W^2))
        public static final double ScrappyMassKg = Units.lbsToKilograms(30.0);
        public static final double ScrappyBumperSizeMeters = Units.inchesToMeters(20.5);
        public static final double ScrappyMOIKgM2 = (1.0 / 12.0) * ScrappyMassKg
            * (ScrappyBumperSizeMeters * ScrappyBumperSizeMeters + ScrappyBumperSizeMeters * ScrappyBumperSizeMeters);

        public static final double MainMassKg = Units.lbsToKilograms(115.0);
        public static final double MainBumperLengthMeters = Units.inchesToMeters(29.16);
        public static final double MainBumperWidthMeters = Units.inchesToMeters(36.25);
        public static final double MainMOIKgM2 = (1.0 / 12.0) * MainMassKg
            * (MainBumperLengthMeters * MainBumperLengthMeters + MainBumperWidthMeters * MainBumperWidthMeters);

        public static final double ScrappyWheelCOF = 0.9;
        public static final double MainWheelCOF = 1.2;

        public static RobotConfig createScrappyRobotConfig() {
            return new RobotConfig(
                ScrappyMassKg,
                ScrappyMOIKgM2,
                new ModuleConfig(
                    Modules.ScrappyWheelDiameterMeters / 2.0,
                    ScrappyMaxModuleSpeedMPS,
                    ScrappyWheelCOF,
                    DCMotor.getNEO(1).withReduction(1.0 / Modules.ScrappyDriveGearRatio),
                    Modules.DriveMotorsLowSupplyCurrentLimit,
                    1
                ),
                ModuleLocations
            );
        }

        // PathPlanner's ModuleConfig treats motor current at (maxDriveSpeed, 12V) as friction (torqueLoss).
        // Passing 5.45 m/s (~90% of Kraken X60's 6.057 m/s free speed @ 5.27:1) gives 38.46 A -> 3.926 N*m
        // torqueLoss, leaving only 0.157 N*m (~0.24 m/s^2) under a 40 A limit. Use 6.00 m/s (~99% free speed)
        // for RobotConfig while keeping MainMaxModuleSpeedMPS and path maxVelocity at 5.45 m/s.
        public static final double MainPathPlannerMaxDriveSpeedMPS = 6.00;

        public static RobotConfig createMainRobotConfig() {
            return new RobotConfig(
                MainMassKg,
                MainMOIKgM2,
                new ModuleConfig(
                    Modules.MainWheelDiameterMeters / 2.0,
                    MainPathPlannerMaxDriveSpeedMPS,
                    MainWheelCOF,
                    DCMotor.getKrakenX60(1).withReduction(1.0 / Modules.MainDriveGearRatio),
                    Modules.DriveMotorsLowSupplyCurrentLimit,
                    1
                ),
                ModuleLocations
            );
        }

        public static RobotConfig getPathPlannerConfig() {
            return RobotIdentity.isScrappy()
                ? createScrappyRobotConfig()
                : createMainRobotConfig();
        }

        // MapleSim configuration (2026 Rebuilt arena)
        public static final Pose2d SimInitialPose = new Pose2d(2.5, 4.0, new Rotation2d());
        public static final boolean SimAddRampColliders = false;
        public static final double SimBatteryNominalVolts = 13.0;
        public static final double SimBatteryMinRestingVolts = 10.8;
        public static final double SimBatteryCapacityAmpHours = 18.0; // Standard FRC battery; lower to test drain faster
        public static final double SimBatteryBaseResistanceOhms = 0.015; // Tuned so fresh full-accel (~200A) sags to ~10.0V
        public static final double SimBatteryIdleCurrentAmps = 2.0;
        public static final double SimBatteryRippleAmplitudeVolts = 0.04; // Subtle idle ripple (~0.01-0.06V)
        public static final double SimBrownoutThresholdVolts = 6.8;
        public static final double SimBrownoutRecoveryVolts = 7.5;
        private static final double SimBatteryFilterTauSeconds = 0.12;
        private static final double SimSteerMOIKgM2 = 0.025; // Must be within MapleSim [0.005, 0.06] bounds
        private static final double SimDriveFrictionVolts = 0.1;
        private static final double SimSteerFrictionVolts = 0.1;

        private static double simBatterySoc = 1.0;
        private static double simBatteryFilteredAmps = 0.0;
        private static double simBatteryRestingVolts = SimBatteryNominalVolts;
        private static double simBatteryResistanceOhms = SimBatteryBaseResistanceOhms;
        private static double simBatteryVoltageVolts = SimBatteryNominalVolts;
        private static double simBatteryTimeSeconds = 0.0;
        private static boolean simBatteryBrownedOut = false;

        public static void updateSimBattery(double dtSeconds) {
            simBatteryTimeSeconds += dtSeconds;
            double rawAmps = Math.max(0.0, SimulatedBattery.getTotalCurrentDrawn().in(Amps));
            double totalAmps = rawAmps + SimBatteryIdleCurrentAmps;
            double alpha = Math.min(1.0, dtSeconds / Math.max(1e-4, SimBatteryFilterTauSeconds));
            simBatteryFilteredAmps += alpha * (totalAmps - simBatteryFilteredAmps);

            double capacityAmpSeconds = Math.max(1.0, SimBatteryCapacityAmpHours * 3600.0);
            simBatterySoc = Math.max(0.0, simBatterySoc - (totalAmps * dtSeconds) / capacityAmpSeconds);

            simBatteryRestingVolts = SimBatteryMinRestingVolts
                + (SimBatteryNominalVolts - SimBatteryMinRestingVolts) * Math.pow(simBatterySoc, 0.7);
            simBatteryResistanceOhms = SimBatteryBaseResistanceOhms * (1.0 + 1.5 * (1.0 - simBatterySoc));
            double rippleVolts = SimBatteryRippleAmplitudeVolts
                * (0.65 * Math.sin(2.0 * Math.PI * 0.37 * simBatteryTimeSeconds)
                 + 0.35 * Math.sin(2.0 * Math.PI * 1.13 * simBatteryTimeSeconds));
            simBatteryVoltageVolts = Math.max(
                0.0,
                Math.min(
                    SimBatteryNominalVolts,
                    simBatteryRestingVolts - simBatteryFilteredAmps * simBatteryResistanceOhms + rippleVolts
                )
            );

            if (!simBatteryBrownedOut && simBatteryVoltageVolts < SimBrownoutThresholdVolts) {
                simBatteryBrownedOut = true;
            } else if (simBatteryBrownedOut && simBatteryVoltageVolts >= SimBrownoutRecoveryVolts) {
                simBatteryBrownedOut = false;
            }
        }

        public static void resetSimBattery() {
            simBatterySoc = 1.0;
            simBatteryFilteredAmps = 0.0;
            simBatteryRestingVolts = SimBatteryNominalVolts;
            simBatteryResistanceOhms = SimBatteryBaseResistanceOhms;
            simBatteryVoltageVolts = SimBatteryNominalVolts;
            simBatteryTimeSeconds = 0.0;
            simBatteryBrownedOut = false;
        }

        public static double getSimBatteryVoltageVolts() {
            return simBatteryVoltageVolts;
        }

        public static double getSimBatterySoc() {
            return simBatterySoc;
        }

        public static double getSimBatteryRestingVolts() {
            return simBatteryRestingVolts;
        }

        public static double getSimBatteryResistanceOhms() {
            return simBatteryResistanceOhms;
        }

        public static boolean isSimBatteryBrownedOut() {
            return simBatteryBrownedOut;
        }

        public static DriveTrainSimulationConfig createDriveTrainSimConfig() {
            if (RobotIdentity.isScrappy()) {
                return DriveTrainSimulationConfig.Default()
                    .withRobotMass(Kilograms.of(ScrappyMassKg))
                    .withBumperSize(Meters.of(ScrappyBumperSizeMeters), Meters.of(ScrappyBumperSizeMeters))
                    .withCustomModuleTranslations(ModuleLocations)
                    .withGyro(COTS.ofPigeon2())
                    .withSwerveModule(new SwerveModuleSimulationConfig(
                        DCMotor.getNEO(1),
                        DCMotor.getNEO(1),
                        1.0 / Modules.ScrappyDriveGearRatio,
                        1.0 / Modules.ScrappySteerGearRatio,
                        Volts.of(SimDriveFrictionVolts),
                        Volts.of(SimSteerFrictionVolts),
                        Meters.of(Modules.ScrappyWheelDiameterMeters / 2.0),
                        KilogramSquareMeters.of(SimSteerMOIKgM2),
                        COTS.WHEELS.COLSONS.cof
                    ));
            }
            return DriveTrainSimulationConfig.Default()
                .withRobotMass(Kilograms.of(MainMassKg))
                .withBumperSize(Meters.of(MainBumperLengthMeters), Meters.of(MainBumperWidthMeters))
                .withCustomModuleTranslations(ModuleLocations)
                .withGyro(COTS.ofPigeon2())
                .withSwerveModule(new SwerveModuleSimulationConfig(
                    DCMotor.getKrakenX60(1),
                    DCMotor.getKrakenX44(1),
                    1.0 / Modules.MainDriveGearRatio,
                    Modules.MainSteerRotorToSensorRatio,
                    Volts.of(SimDriveFrictionVolts),
                    Volts.of(SimSteerFrictionVolts),
                    Meters.of(Modules.MainWheelDiameterMeters / 2.0),
                    KilogramSquareMeters.of(SimSteerMOIKgM2),
                    COTS.WHEELS.DEFAULT_NEOPRENE_TREAD.cof
                ));
        }
    }

    public static final class Blinkin {
        public interface BlinkinPattern {
            double getValue();
            String name();
        }

        public enum SolidColors implements BlinkinPattern {
            HOT_PINK(0.57), DARK_RED(0.59), RED(0.61), RED_ORANGE(0.63),
            ORANGE(0.65), GOLD(0.67), YELLOW(0.69), LAWN_GREEN(0.71),
            LIME(0.73), DARK_GREEN(0.75), GREEN(0.77), BLUE_GREEN(0.79),
            AQUA(0.81), SKY_BLUE(0.83), DARK_BLUE(0.85), BLUE(0.87),
            BLUE_VIOLET(0.89), VIOLET(0.91), WHITE(0.93), GRAY(0.95),
            DARK_GRAY(0.97), BLACK(0.99);

            public final double value;
            SolidColors(double value) {this.value = value;}
            @Override public double getValue() {return value;}
        }

        public enum Strobe implements BlinkinPattern {
            RED(-0.11), BLUE(-0.09), GOLD(-0.07), WHITE(-0.05), COLOR1(0.15), COLOR2(0.35);
            public final double value;
            Strobe(double value) {this.value = value;}
            @Override public double getValue() {return value;}
        }

        public enum Heartbeat implements BlinkinPattern {
            RED(-0.25), BLUE(-0.23), WHITE(-0.21), GRAY(-0.19),
            COLOR1SLOW(0.03), COLOR1MEDIUM(0.05), COLOR1FAST(0.07),
            COLOR2SLOW(0.23), COLOR2MEDIUM(0.25), COLOR2FAST(0.27);
            public final double value;
            Heartbeat(double value) {this.value = value;}
            @Override public double getValue() {return value;}
        }
    }
}

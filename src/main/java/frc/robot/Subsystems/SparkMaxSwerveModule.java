package frc.robot.Subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.List;

public class SparkMaxSwerveModule extends SubsystemBase implements SwerveModule {
    private final SparkMax driveMotor;
    private final int driveMotorID;
    private final RelativeEncoder driveMotorEncoder;

    private final SparkMax steerMotor;
    private final RelativeEncoder steerMotorEncoder;
    private final SparkClosedLoopController steerController;

    private final int encoderID;
    private final CANcoder moduleEncoder;
    private final StatusSignal<Angle> encoderPosition;
    private final StatusSignal<Angle> encoderAbsolutePosition;
    private final StatusSignal<AngularVelocity> encoderVelocity;

    private final Alert driveErrorAlert;
    private final Alert steerErrorAlert;
    private final Alert driveFaultAlert;
    private final Alert steerFaultAlert;
    private final Alert encoderOfflineAlert;

    public SparkMaxSwerveModule(int driveMotorID, int steerMotorID, int encoderID) {
        this.driveMotorID = driveMotorID;
        this.encoderID = encoderID;

        driveErrorAlert = new Alert("Scrappy module " + encoderID + " drive SparkMax (" + driveMotorID + ") REVLib error", AlertType.kError);
        steerErrorAlert = new Alert("Scrappy module " + encoderID + " steer SparkMax (" + steerMotorID + ") REVLib error", AlertType.kError);
        driveFaultAlert = new Alert("Scrappy module " + encoderID + " drive SparkMax (" + driveMotorID + ") active fault", AlertType.kWarning);
        steerFaultAlert = new Alert("Scrappy module " + encoderID + " steer SparkMax (" + steerMotorID + ") active fault", AlertType.kWarning);
        encoderOfflineAlert = new Alert("Scrappy module " + encoderID + " CANcoder (" + encoderID + ") disconnected", AlertType.kError);

        // CTRE CANcoder on CANivore with high-refresh position, absolute position, and velocity
        moduleEncoder = new CANcoder(encoderID, Constants.RobotCANBus);
        var steerEncoderConfig = new CANcoderConfiguration();
        moduleEncoder.getConfigurator().refresh(steerEncoderConfig);
        steerEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
        moduleEncoder.getConfigurator().apply(steerEncoderConfig);

        encoderPosition = moduleEncoder.getPosition(false);
        encoderAbsolutePosition = moduleEncoder.getAbsolutePosition(false);
        encoderVelocity = moduleEncoder.getVelocity(false);
        BaseStatusSignal.setUpdateFrequencyForAll(
            Constants.OdometrySignalFrequencyHz,
            encoderPosition,
            encoderAbsolutePosition,
            encoderVelocity
        );
        moduleEncoder.optimizeBusUtilization();

        // Drive SparkMax
        driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);
        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig.inverted(true);
        driveConfig.smartCurrentLimit(40);
        driveConfig.idleMode(IdleMode.kBrake);
        driveConfig.encoder
            .positionConversionFactor(Constants.Modules.ScrappyDrivePositionConversionFactor)
            .velocityConversionFactor(Constants.Modules.ScrappyDriveVelocityConversionFactor);
        driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        driveMotorEncoder = driveMotor.getEncoder();

        // Steer SparkMax with onboard MAXMotion position profile + continuous wrapping [-0.5, 0.5]
        steerMotor = new SparkMax(steerMotorID, MotorType.kBrushless);
        SparkMaxConfig steerConfig = new SparkMaxConfig();
        steerConfig.inverted(true);
        steerConfig.idleMode(IdleMode.kBrake);
        steerConfig.smartCurrentLimit(20);
        steerConfig.encoder
            .positionConversionFactor(Constants.Modules.ScrappySteerPositionConversionFactor)
            .velocityConversionFactor(Constants.Modules.ScrappySteerVelocityConversionFactor);
        steerConfig.closedLoop
            .pid(Constants.Modules.ScrappySteerKP, Constants.Modules.ScrappySteerKI, Constants.Modules.ScrappySteerKD)
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(-0.5, 0.5);
        steerConfig.closedLoop.feedForward.kV(Constants.Modules.ScrappySteerKV);
        steerConfig.closedLoop.maxMotion
            .cruiseVelocity(Constants.Modules.ScrappyMaxMotionCruiseVelocityRPM)
            .maxAcceleration(Constants.Modules.ScrappyMaxMotionMaxAccelRPMPerSec)
            .allowedProfileError(Constants.Modules.ScrappyMaxMotionAllowedErrorRot);
        steerMotor.configure(steerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        steerMotorEncoder = steerMotor.getEncoder();
        steerController = steerMotor.getClosedLoopController();

        double initialRotations = encoderAbsolutePosition.waitForUpdate(0.1).getValueAsDouble();
        steerMotorEncoder.setPosition(initialRotations);
    }

    @Override
    public List<BaseStatusSignal> getCtreSignals() {
        return List.of(encoderPosition, encoderAbsolutePosition, encoderVelocity);
    }

    @Override
    public String getModuleName() {
        return "Module" + encoderID;
    }

    @Override
    public void setTargetState(SwerveModuleState targetState) {
        Rotation2d currentAngle = Rotation2d.fromRotations(getModuleAngRotations());
        targetState.optimize(currentAngle);
        targetState.cosineScale(currentAngle);

        steerController.setSetpoint(targetState.angle.getRotations(), ControlType.kMAXMotionPositionControl);

        double clampedSpeed = MathUtil.clamp(targetState.speedMetersPerSecond / Constants.attainableMaxModuleSpeedMPS, -1.0, 1.0);
        driveMotor.setVoltage(clampedSpeed * Constants.DutyCycleToVoltage);
    }

    @Override
    public void setDriveVoltage(double volts) {
        steerController.setSetpoint(0.0, ControlType.kMAXMotionPositionControl);
        driveMotor.setVoltage(volts);
    }

    @Override
    public double getDriveVoltage() {
        return driveMotor.getAppliedOutput() * driveMotor.getBusVoltage();
    }

    @Override
    public Command calibrate() {
        return runOnce(() -> {
            double adjustedEncoderValue = encoderAbsolutePosition.refresh().getValueAsDouble();
            var steerEncoderConfig = new CANcoderConfiguration();
            moduleEncoder.getConfigurator().refresh(steerEncoderConfig);
            double offset = steerEncoderConfig.MagnetSensor.MagnetOffset;
            double rawEncoderValue = adjustedEncoderValue - offset;

            // Wrap into [-0.5, 0.5) so MagnetOffset is guaranteed within Phoenix 6's [-1.0, 1.0] bounds
            steerEncoderConfig.MagnetSensor.MagnetOffset = MathUtil.inputModulus(-rawEncoderValue, -0.5, 0.5);
            StatusCode applyStatus = moduleEncoder.getConfigurator().apply(steerEncoderConfig);

            // Wait past any in-flight CAN frame so verification reads the post-config angle
            encoderAbsolutePosition.waitForUpdate(0.1);
            double newZero = MathUtil.inputModulus(encoderAbsolutePosition.waitForUpdate(0.1).getValueAsDouble(), -0.5, 0.5);
            steerMotorEncoder.setPosition(newZero);

            if (applyStatus.isOK() && Math.abs(newZero) < 0.01) {
                System.out.println("Successfully calibrated Scrappy swerve " + encoderID);
            } else {
                System.out.println("Scrappy swerve " + encoderID + " calibration failed (status=" + applyStatus + ", read=" + newZero + ")");
            }
        }).ignoringDisable(true).withName("Calibrate");
    }

    @Override
    public void periodic() {
        // Re-sync NEO steer encoder to CANcoder while disabled to heal boot-order races or backlash drift
        if (DriverStation.isDisabled() && moduleEncoder.isConnected()) {
            double absRot = getModuleAngRotations();
            double relRot = MathUtil.inputModulus(steerMotorEncoder.getPosition(), -0.5, 0.5);
            if (Math.abs(MathUtil.inputModulus(absRot - relRot, -0.5, 0.5)) > 0.01) {
                steerMotorEncoder.setPosition(absRot);
            }
        }

        // Error-only Spark Max health checks (no voltage heuristics)
        driveErrorAlert.set(driveMotor.getLastError() != REVLibError.kOk);
        steerErrorAlert.set(steerMotor.getLastError() != REVLibError.kOk);
        driveFaultAlert.set(driveMotor.hasActiveFault());
        steerFaultAlert.set(steerMotor.hasActiveFault());
        encoderOfflineAlert.set(!moduleEncoder.isConnected());

        SmartDashboard.putNumber("S" + driveMotorID, getModuleAngRotations());
    }

    @Override
    public double getModuleAngRotations() {
        return MathUtil.inputModulus(
            BaseStatusSignal.getLatencyCompensatedValueAsDouble(encoderAbsolutePosition, encoderVelocity),
            -0.5,
            0.5
        );
    }

    @Override
    public SwerveModulePosition getModulePosition() {
        return new SwerveModulePosition(
            driveMotorEncoder.getPosition(),
            Rotation2d.fromRotations(getModuleAngRotations())
        );
    }

    @Override
    public SwerveModuleState getModuleState() {
        return new SwerveModuleState(
            driveMotorEncoder.getVelocity(),
            Rotation2d.fromRotations(getModuleAngRotations())
        );
    }
}

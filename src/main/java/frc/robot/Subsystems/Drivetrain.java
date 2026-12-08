package frc.robot.Subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.wpilibj2.command.Commands.parallel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.signals.UpdateModeValue;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Commands.DriveFieldRelative;
import frc.robot.Constants;
import frc.robot.Elastic;
import frc.robot.Utils;
import java.util.List;
import java.util.Optional;
import java.util.Set;

public class Drivetrain extends SubsystemBase {
    private final Pigeon2 IMU;
    private final StatusSignal<Angle> pigeonYaw;
    private final StatusSignal<AngularVelocity> pigeonYawRate;

    private final Optional<CANrange> CANRange;
    private final Optional<StatusSignal<Distance>> canRangeDistance;
    private final Optional<StatusSignal<Boolean>> canRangeDetected;

    public final SwerveModule[] modules;
    private final SwerveDriveKinematics kinematics;

    private ChassisSpeeds limitedRobotSpeeds = new ChassisSpeeds();
    private double lastSlewTimestamp = Timer.getFPGATimestamp();

    private final PIDController visionForwardBackController = new PIDController(Constants.Drivetrain.TranslationKP, 0, 0);
    private final PIDController visionSidewaysController = new PIDController(Constants.Drivetrain.TranslationKP, 0, 0);
    private final PIDController visionRotationsController = new PIDController(Constants.Drivetrain.RotationKP, 0, 0);

    private final SwerveDrivePoseEstimator poseEstimator;
    private final SwerveDriveOdometry simOdometry;
    private final Vision vision = new Vision();
    private boolean headingInitialized;
    private boolean crashAvoidance;
    private final Field2d field = new Field2d();

    private final Alert pigeonNotConnectedAlert = new Alert("Pigeon disconnected!", AlertType.kError);
    private final Alert pathPlannerConfigAlert = new Alert("PathPlanner RobotConfig failed to load — autos disabled", AlertType.kError);
    private final SysIdRoutine driveSysIdRoutine;

    private final StructArrayPublisher<SwerveModuleState> measuredSwerveStatesPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Measured Swerve States", SwerveModuleState.struct)
            .publish();
    private final StructArrayPublisher<SwerveModuleState> desiredSwerveStatesPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Desired Swerve States", SwerveModuleState.struct)
            .publish();
    private final StructPublisher<ChassisSpeeds> measuredSpeedsPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("Measured Speeds", ChassisSpeeds.struct)
            .publish();
    private final StructPublisher<ChassisSpeeds> desiredSpeedsPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("Desired Speeds", ChassisSpeeds.struct)
            .publish();

    public Drivetrain(SwerveModule[] modules, CommandXboxController controller) {
        IMU = new Pigeon2(Constants.PigeonID, Constants.AnyCanivoreCANBus);
        pigeonYaw = IMU.getYaw(false);
        pigeonYawRate = IMU.getAngularVelocityZWorld(false);
        BaseStatusSignal.setUpdateFrequencyForAll(Constants.OdometrySignalFrequencyHz, pigeonYaw, pigeonYawRate);
        IMU.optimizeBusUtilization();

        if (Constants.HAS_CANRANGE) {
            CANrange cr = new CANrange(Constants.CANRangeID, Constants.AnyCanivoreCANBus);
            CANrangeConfiguration crConfig = new CANrangeConfiguration();
            crConfig.ToFParams.UpdateMode = UpdateModeValue.LongRangeUserFreq;
            crConfig.ToFParams.UpdateFrequency = Constants.TelemetrySignalFrequencyHz;
            crConfig.ProximityParams.MinSignalStrengthForValidMeasurement = 2500;
            crConfig.ProximityParams.ProximityThreshold = Constants.ProximityThreshold;
            crConfig.ProximityParams.ProximityHysteresis = Constants.ProximityHysteresis;
            cr.getConfigurator().apply(crConfig);
            if (RobotBase.isSimulation()) {
                cr.getSimState().setDistance(10.0);
            }

            StatusSignal<Distance> distSig = cr.getDistance(false);
            StatusSignal<Boolean> detSig = cr.getIsDetected(false);
            BaseStatusSignal.setUpdateFrequencyForAll(Constants.TelemetrySignalFrequencyHz, distSig, detSig);
            cr.optimizeBusUtilization();

            CANRange = Optional.of(cr);
            canRangeDistance = Optional.of(distSig);
            canRangeDetected = Optional.of(detSig);

            SmartDashboard.putBoolean("Crash avoidance", false);
        }
        else {
            CANRange = Optional.empty();
            canRangeDistance = Optional.empty();
            canRangeDetected = Optional.empty();
        }

        this.modules = modules;
        refreshCtreSignals();

        kinematics = new SwerveDriveKinematics(Constants.moduleLocations);
        visionRotationsController.enableContinuousInput(-Math.PI, Math.PI);
        setDefaultCommand(new DriveFieldRelative(this, controller));

        Rotation2d initialGyro = getGyroscopeRotation();
        SwerveModulePosition[] initialPositions = getModulePositions();
        poseEstimator = new SwerveDrivePoseEstimator(
            kinematics,
            initialGyro,
            initialPositions,
            new Pose2d(),
            VecBuilder.fill(
                Constants.Drivetrain.Odometry.PositionStdDev,
                Constants.Drivetrain.Odometry.PositionStdDev,
                Constants.Drivetrain.Odometry.AngleStdDev
            ),
            VecBuilder.fill(999999, 999999, 999999)
        );
        simOdometry = RobotBase.isSimulation()
            ? new SwerveDriveOdometry(kinematics, initialGyro, initialPositions, new Pose2d())
            : null;

        driveSysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                Volts.of(7),
                null,
                null
            ),
            new SysIdRoutine.Mechanism(
                this::runDriveCharacterizationVolts,
                this::logDriveMotors,
                this
            )
        );

        SmartDashboard.putData("Field", field);
        PathPlannerLogging.setLogTargetPoseCallback((pose) -> field.getObject("target pose").setPose(pose));
        PathPlannerLogging.setLogActivePathCallback((poses) -> field.getObject("path").setPoses(poses));

        SmartDashboard.putData(calibrate());
        SmartDashboard.putData(resetVisionFilter());
        SmartDashboard.putData("SysId/Quasistatic Forward", sysIdQuasistaticForward());
        SmartDashboard.putData("SysId/Quasistatic Reverse", sysIdQuasistaticReverse());
        SmartDashboard.putData("SysId/Dynamic Forward", sysIdDynamicForward());
        SmartDashboard.putData("SysId/Dynamic Reverse", sysIdDynamicReverse());
        SmartDashboard.putData(this);

        RobotConfig config = null;
        try {
            config = Constants.Drivetrain.getPathPlannerConfig();
        } catch (Exception e) {
            e.printStackTrace();
            try {
                config = RobotConfig.fromGUISettings();
            } catch (Exception guiException) {
                guiException.printStackTrace();
                pathPlannerConfigAlert.set(true);
                Elastic.sendNotification(new Elastic.Notification(
                    Elastic.NotificationLevel.ERROR,
                    "PathPlanner Config Failed",
                    "Code and GUI RobotConfig failed to load — autos disabled"
                ));
            }
        }

        if (config != null) {
            AutoBuilder.configure(
                this::getPose,
                this::resetPose,
                this::getChassisSpeed,
                (speeds, feedforwards) -> drive(speeds),
                new PPHolonomicDriveController(
                    new PIDConstants(Constants.Drivetrain.TranslationKP, 0, 0),
                    new PIDConstants(Constants.Drivetrain.RotationKP, 0, 0)
                ),
                config,
                () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
                this
            );
        }
    }

    private void refreshCtreSignals() {
        if (CANRange.isPresent()) {
            BaseStatusSignal.refreshAll(pigeonYaw, pigeonYawRate, canRangeDistance.get(), canRangeDetected.get());
        } else {
            BaseStatusSignal.refreshAll(pigeonYaw, pigeonYawRate);
        }
    }

    public void resetSlewRateLimiters() {
        limitedRobotSpeeds = DriverStation.isDisabled() ? new ChassisSpeeds() : getChassisSpeed();
        lastSlewTimestamp = Timer.getFPGATimestamp();
    }

    private void runDriveCharacterizationVolts(Voltage volts) {
        double outputVolts = volts.in(Volts);
        for (SwerveModule module : modules) {
            module.setDriveVoltage(outputVolts);
        }
        resetSlewRateLimiters();
    }

    private void logDriveMotors(SysIdRoutineLog log) {
        for (SwerveModule module : modules) {
            SwerveModulePosition pos = module.getModulePosition();
            SwerveModuleState state = module.getModuleState();
            log.motor(module.getModuleName())
                .voltage(Volts.of(module.getDriveVoltage()))
                .linearPosition(Meters.of(pos.distanceMeters))
                .linearVelocity(MetersPerSecond.of(state.speedMetersPerSecond));
        }
    }

    public Command sysIdQuasistaticForward() {
        return driveSysIdRoutine.quasistatic(SysIdRoutine.Direction.kForward).withName("SysId Quasistatic Fwd");
    }

    public Command sysIdQuasistaticReverse() {
        return driveSysIdRoutine.quasistatic(SysIdRoutine.Direction.kReverse).withName("SysId Quasistatic Rev");
    }

    public Command sysIdDynamicForward() {
        return driveSysIdRoutine.dynamic(SysIdRoutine.Direction.kForward).withName("SysId Dynamic Fwd");
    }

    public Command sysIdDynamicReverse() {
        return driveSysIdRoutine.dynamic(SysIdRoutine.Direction.kReverse).withName("SysId Dynamic Rev");
    }

    public Optional<Pose2d> getTargetPose(int tagId, Translation2d offset, Rotation2d theta) {
        return Vision.getTargetPose(tagId, offset, theta);
    }

    public Command aimAtTag(int tagId, Translation2d offset, Rotation2d theta) {
        return getTargetPose(tagId, offset, theta)
            .map(this::driveToPose)
            .orElse(Commands.none());
    }

    public Command driveToPose(Pose2d targetPose) {
        return run(() -> {
            Pose2d robotPose = getPose();
            double deadband = Constants.Drivetrain.autoAimDeadband;

            double forwardVelocity = MathUtil.clamp(
                Utils.deadband(visionForwardBackController.calculate(robotPose.getX(), targetPose.getX()), deadband),
                -Constants.attainableMaxModuleSpeedMPS,
                Constants.attainableMaxModuleSpeedMPS
            );
            double sidewaysVelocity = MathUtil.clamp(
                Utils.deadband(visionSidewaysController.calculate(robotPose.getY(), targetPose.getY()), deadband),
                -Constants.attainableMaxModuleSpeedMPS,
                Constants.attainableMaxModuleSpeedMPS
            );
            double angularVelocity = MathUtil.clamp(
                Utils.deadband(
                    visionRotationsController.calculate(robotPose.getRotation().getRadians(), targetPose.getRotation().getRadians()),
                    deadband
                ),
                -Constants.attainableMaxRotationalVelocityRPS,
                Constants.attainableMaxRotationalVelocityRPS
            );

            driveFieldRelative(new ChassisSpeeds(forwardVelocity, sidewaysVelocity, angularVelocity), robotPose.getRotation());
        }).beforeStarting(() -> {
            visionForwardBackController.reset();
            visionSidewaysController.reset();
            visionRotationsController.reset();
        });
    }

    public Command aimAtTagPP(int tagId, Translation2d offset, Rotation2d theta) {
        return getTargetPose(tagId, offset, theta)
            .map(this::driveToPosePP)
            .orElse(Commands.none());
    }

    private boolean isAtPose(Pose2d targetPose) {
        Pose2d robotPose = getPose();
        double posError = targetPose.getTranslation().getDistance(robotPose.getTranslation());
        double rotErrorDeg = Math.abs(targetPose.getRotation().minus(robotPose.getRotation()).getDegrees());
        return posError < 0.02 && rotErrorDeg < 2.0;
    }

    public Command driveToPosePP(Pose2d targetPose) {
        return Commands.defer(() -> {
            if (!AutoBuilder.isConfigured()) {
                return Commands.none();
            }

            Pose2d robotPose = getPose();
            Translation2d delta = targetPose.getTranslation().minus(robotPose.getTranslation());
            double rotErrorDeg = Math.abs(targetPose.getRotation().minus(robotPose.getRotation()).getDegrees());

            if (delta.getNorm() < 0.05) {
                return rotErrorDeg >= 2.0
                    ? driveToPose(targetPose).until(() -> isAtPose(targetPose)).finallyDo(() -> drive(new ChassisSpeeds()))
                    : Commands.none();
            }

            Rotation2d travelDirection = delta.getAngle();

            PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(List.of(
                    new Pose2d(robotPose.getTranslation(), travelDirection),
                    new Pose2d(targetPose.getTranslation(), travelDirection)
                )),
                new PathConstraints(3.0, 3.0, Units.degreesToRadians(540), Units.degreesToRadians(720)),
                null,
                new GoalEndState(0.0, targetPose.getRotation())
            );
            path.preventFlipping = true;

            return AutoBuilder.followPath(path);
        }, Set.of(this));
    }

    @Override
    public void periodic() {
        refreshCtreSignals();

        if (DriverStation.isDisabled()) {
            resetSlewRateLimiters();
        }

        Rotation2d gyroRotation = getGyroscopeRotation();
        SwerveModulePosition[] modulePositions = getModulePositions();
        poseEstimator.update(gyroRotation, modulePositions);
        if (simOdometry != null) {
            simOdometry.update(gyroRotation, modulePositions);
        }

        if (vision.update(poseEstimator, field, headingInitialized)) {
            headingInitialized = true;
        }

        setHeadingOffset();

        field.setRobotPose(poseEstimator.getEstimatedPosition());
        pigeonNotConnectedAlert.set(!IMU.isConnected());
        measuredSpeedsPublisher.set(getChassisSpeed());
        measuredSwerveStatesPublisher.set(getModuleStates());

        if (CANRange.isPresent()) {
            crashAvoidance = SmartDashboard.getBoolean("Crash avoidance", false);
            double distanceMeters = canRangeDistance.get().getValueAsDouble();
            SmartDashboard.putBoolean("CANRange proximity", canRangeDetected.get().getValue());
            SmartDashboard.putNumber("CANRange distance", Utils.roundToPlaces(distanceMeters, 2));
            SmartDashboard.putNumber(
                "CANRange distance to center",
                Utils.roundToPlaces(distanceMeters + Constants.CANRangeToCenter, 2)
            );
        }
    }

    @Override
    public void simulationPeriodic() {
        IMU.getSimState().addYaw(Math.toDegrees(getChassisSpeed().omegaRadiansPerSecond * 0.02));
        if (simOdometry != null) {
            vision.updateSim(simOdometry.getPoseMeters());
        }
    }

    private void setHeadingOffset() {
        if (!headingInitialized
            && DriverStation.isDisabled()
            && DriverStation.getAlliance().isPresent()
        ) {
            Rotation2d targetRotation = getFieldRotationTransform();
            if (Math.abs(getPose().getRotation().minus(targetRotation).getRadians()) > 1e-3) {
                poseEstimator.resetRotation(targetRotation);
                if (simOdometry != null) {
                    simOdometry.resetRotation(targetRotation);
                }
            }
        }
    }

    public boolean getIsDetected() {
        return canRangeDetected.map(StatusSignal::getValue).orElse(false);
    }

    public Rotation2d getFieldRotationTransform() {
        boolean isRed = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
        return isRed ? Rotation2d.fromDegrees(180) : new Rotation2d();
    }

    public Rotation2d getGyroscopeRotation() {
        return Rotation2d.fromDegrees(
            BaseStatusSignal.getLatencyCompensatedValueAsDouble(pigeonYaw, pigeonYawRate)
        );
    }

    public void resetGyro() {
        Pose2d pose = getPose();
        if (IMU.setYaw(0.0, 0.05).isOK()) {
            pigeonYaw.waitForUpdate(0.05);
            pigeonYawRate.refresh();
        }
        Rotation2d currentGyro = getGyroscopeRotation();
        poseEstimator.resetPosition(currentGyro, getModulePositions(), pose);
        if (simOdometry != null) {
            simOdometry.resetPosition(currentGyro, getModulePositions(), pose);
        }
    }

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    private void resetPose(Pose2d pose) {
        if (simOdometry != null) {
            simOdometry.resetPose(pose);
            vision.resetSimPose(pose);
            poseEstimator.resetPose(pose);
            headingInitialized = true;
            return;
        }

        if (!vision.hasReceivedMeasurement()) {
            poseEstimator.resetPose(pose);
            headingInitialized = true;
        } else if (!headingInitialized) {
            poseEstimator.resetRotation(pose.getRotation());
            headingInitialized = true;
        }
    }

    public Command resetVisionFilter() {
        return runOnce(() -> {
            vision.resetFilter();
            headingInitialized = false;
        })
            .ignoringDisable(true)
            .withName("Reset Vision Filter");
    }

    public Command calibrate() {
        return parallel(
            modules[0].calibrate(),
            modules[1].calibrate(),
            modules[2].calibrate(),
            modules[3].calibrate()
        ).ignoringDisable(true).withName("Calibrate");
    }

    public Command lockWheels() {
        Rotation2d[] xAngles = {
            Rotation2d.fromDegrees(45),
            Rotation2d.fromDegrees(-45),
            Rotation2d.fromDegrees(-45),
            Rotation2d.fromDegrees(45)
        };
        return run(() -> {
            resetSlewRateLimiters();
            for (int i = 0; i < modules.length; ++i) {
                modules[i].setTargetState(new SwerveModuleState(0, xAngles[i]));
            }
        }).withName("Lock Wheels");
    }

    public void drive(ChassisSpeeds chassisSpeeds) {
        setModuleTargetStates(chassisSpeeds);
    }

    public void driveFieldRelative(ChassisSpeeds chassisSpeeds) {
        driveFieldRelative(chassisSpeeds, getGyroscopeRotation());
    }

    public void driveFieldRelative(ChassisSpeeds fieldSpeeds, Rotation2d heading) {
        ChassisSpeeds robotRelative = ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, heading);

        if (Constants.HAS_CANRANGE && crashAvoidance && getIsDetected()) {
            if (robotRelative.vxMetersPerSecond > 0) {
                robotRelative.vxMetersPerSecond = 0;
            }
            if (limitedRobotSpeeds.vxMetersPerSecond > 0) {
                limitedRobotSpeeds = new ChassisSpeeds(
                    0.0,
                    limitedRobotSpeeds.vyMetersPerSecond,
                    limitedRobotSpeeds.omegaRadiansPerSecond
                );
            }
        }

        setModuleTargetStates(robotRelative);
    }

    private ChassisSpeeds limitChassisAcceleration(ChassisSpeeds targetRobotSpeeds) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastSlewTimestamp;
        lastSlewTimestamp = now;
        if (dt <= 0.0 || dt > 0.1) {
            dt = 0.02;
        }

        Translation2d prevLinear = new Translation2d(
            limitedRobotSpeeds.vxMetersPerSecond,
            limitedRobotSpeeds.vyMetersPerSecond
        ).rotateBy(Rotation2d.fromRadians(-limitedRobotSpeeds.omegaRadiansPerSecond * dt));

        Translation2d targetLinear = new Translation2d(
            targetRobotSpeeds.vxMetersPerSecond,
            targetRobotSpeeds.vyMetersPerSecond
        );

        Translation2d deltaLinear = targetLinear.minus(prevLinear);
        double maxLinearStep = Constants.Drivetrain.TranslationMaxAccelMPS2 * dt;
        double deltaLinearNorm = deltaLinear.getNorm();
        Translation2d nextLinear = deltaLinearNorm > maxLinearStep
            ? prevLinear.plus(deltaLinear.times(maxLinearStep / deltaLinearNorm))
            : targetLinear;

        double maxAngularStep = Constants.Drivetrain.RotationMaxAccelRadPS2 * dt;
        double deltaOmega = MathUtil.clamp(
            targetRobotSpeeds.omegaRadiansPerSecond - limitedRobotSpeeds.omegaRadiansPerSecond,
            -maxAngularStep,
            maxAngularStep
        );
        double nextOmega = limitedRobotSpeeds.omegaRadiansPerSecond + deltaOmega;

        limitedRobotSpeeds = new ChassisSpeeds(nextLinear.getX(), nextLinear.getY(), nextOmega);
        return limitedRobotSpeeds;
    }

    public void setModuleTargetStates(ChassisSpeeds chassisSpeeds) {
        chassisSpeeds = limitChassisAcceleration(chassisSpeeds);
        chassisSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);
        desiredSpeedsPublisher.set(chassisSpeeds);
        SwerveModuleState[] targetStates = kinematics.toSwerveModuleStates(chassisSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, Constants.attainableMaxModuleSpeedMPS);
        for (int i = 0; i < modules.length; ++i) {
            modules[i].setTargetState(targetStates[i]);
        }
        desiredSwerveStatesPublisher.set(targetStates);
    }

    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            modules[0].getModulePosition(),
            modules[1].getModulePosition(),
            modules[2].getModulePosition(),
            modules[3].getModulePosition()
        };
    }

    public SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
            modules[0].getModuleState(),
            modules[1].getModuleState(),
            modules[2].getModuleState(),
            modules[3].getModuleState()
        };
    }

    public ChassisSpeeds getChassisSpeed() {
        return kinematics.toChassisSpeeds(getModuleStates());
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.setSmartDashboardType("SwerveDrive");

        var frontLeftModule = modules[0];
        var frontRightModule = modules[1];
        var backLeftModule = modules[2];
        var backRightModule = modules[3];

        builder.addDoubleProperty("Front Left Angle", () -> frontLeftModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Front Left Velocity", () -> frontLeftModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Front Right Angle", () -> frontRightModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Front Right Velocity", () -> frontRightModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Back Left Angle", () -> backLeftModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Back Left Velocity", () -> backLeftModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Back Right Angle", () -> backRightModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Back Right Velocity", () -> backRightModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Robot Angle", () -> getGyroscopeRotation().getRadians(), null);
    }
}

package frc.robot.Subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.wpilibj2.command.Commands.parallel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.StatusSignalCollection;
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
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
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
import frc.robot.Utils;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Drivetrain extends SubsystemBase {
    private final Pigeon2 IMU;
    private final StatusSignal<Angle> pigeonYaw;
    private final StatusSignal<AngularVelocity> pigeonYawRate;

    private final Optional<CANrange> CANRange;
    private final Optional<StatusSignal<Distance>> canRangeDistance;
    private final Optional<StatusSignal<Boolean>> canRangeDetected;

    private final StatusSignalCollection ctreSignals = new StatusSignalCollection();

    public final SwerveModule[] modules;
    private final SwerveDriveKinematics kinematics;

    private static final double TRANSLATION_MAX_ACCEL_MPS2 = 25.0;
    private static final double ROTATION_MAX_ACCEL_RAD_PS2 = 50.0;
    private final SlewRateLimiter translationXLimiter = new SlewRateLimiter(TRANSLATION_MAX_ACCEL_MPS2);
    private final SlewRateLimiter translationYLimiter = new SlewRateLimiter(TRANSLATION_MAX_ACCEL_MPS2);
    private final SlewRateLimiter rotationLimiter = new SlewRateLimiter(ROTATION_MAX_ACCEL_RAD_PS2);

    private final PIDController visionForwardBackController = new PIDController(Constants.Drivetrain.TranslationKP, 0, 0);
    private final PIDController visionSidewaysController = new PIDController(Constants.Drivetrain.TranslationKP, 0, 0);
    private final PIDController visionRotationsController = new PIDController(Constants.Drivetrain.RotationKP, 0, 0);

    private final SwerveDrivePoseEstimator poseEstimator;
    private boolean hasReceivedVisionMeasurement;
    private boolean headingInitialized;
    private boolean crashAvoidance;
    private final Field2d field = new Field2d();

    private record CameraSetup(PhotonCamera camera, PhotonPoseEstimator estimator) {}
    private final List<CameraSetup> cameras = new ArrayList<>();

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
        IMU = new Pigeon2(Constants.PigeonID, Constants.RobotCANBus);
        pigeonYaw = IMU.getYaw(false);
        pigeonYawRate = IMU.getAngularVelocityZWorld(false);
        BaseStatusSignal.setUpdateFrequencyForAll(Constants.OdometrySignalFrequencyHz, pigeonYaw, pigeonYawRate);
        IMU.optimizeBusUtilization();
        ctreSignals.addSignals(pigeonYaw, pigeonYawRate);

        if (Constants.HAS_CANRANGE) {
            CANrange cr = new CANrange(Constants.CANRangeID, Constants.RobotCANBus);
            CANrangeConfiguration crConfig = new CANrangeConfiguration();
            crConfig.ToFParams.UpdateMode = UpdateModeValue.LongRangeUserFreq;
            crConfig.ToFParams.UpdateFrequency = Constants.TelemetrySignalFrequencyHz;
            crConfig.ProximityParams.MinSignalStrengthForValidMeasurement = 2500;
            crConfig.ProximityParams.ProximityThreshold = Constants.ProximityThreshold;
            crConfig.ProximityParams.ProximityHysteresis = Constants.ProximityHysteresis;
            cr.getConfigurator().apply(crConfig);

            StatusSignal<Distance> distSig = cr.getDistance(false);
            StatusSignal<Boolean> detSig = cr.getIsDetected(false);
            BaseStatusSignal.setUpdateFrequencyForAll(Constants.TelemetrySignalFrequencyHz, distSig, detSig);
            cr.optimizeBusUtilization();

            CANRange = Optional.of(cr);
            canRangeDistance = Optional.of(distSig);
            canRangeDetected = Optional.of(detSig);
            ctreSignals.addSignals(distSig, detSig);

            SmartDashboard.putBoolean("Crash avoidance", false);
        } else {
            CANRange = Optional.empty();
            canRangeDistance = Optional.empty();
            canRangeDetected = Optional.empty();
        }

        this.modules = modules;
        for (SwerveModule module : modules) {
            ctreSignals.addSignals(module.getCtreSignals());
        }

        ctreSignals.refreshAll();

        kinematics = new SwerveDriveKinematics(Constants.moduleLocations);
        visionRotationsController.enableContinuousInput(-Math.PI, Math.PI);
        setDefaultCommand(new DriveFieldRelative(this, controller));

        for (Constants.Drivetrain.CameraConfig cameraConfig : Constants.Drivetrain.Cameras) {
            cameras.add(new CameraSetup(
                new PhotonCamera(cameraConfig.name()),
                new PhotonPoseEstimator(Constants.Drivetrain.FieldLayout, cameraConfig.transform())
            ));
        }

        poseEstimator = new SwerveDrivePoseEstimator(
            kinematics,
            getGyroscopeRotation(),
            getModulePositions(),
            new Pose2d(),
            VecBuilder.fill(
                Constants.Drivetrain.Odometry.PositionStdDev,
                Constants.Drivetrain.Odometry.PositionStdDev,
                Constants.Drivetrain.Odometry.AngleStdDev
            ),
            VecBuilder.fill(999999, 999999, 999999)
        );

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
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
            pathPlannerConfigAlert.set(true);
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

    public void resetSlewRateLimiters() {
        translationXLimiter.reset(0.0);
        translationYLimiter.reset(0.0);
        rotationLimiter.reset(0.0);
    }

    private void runDriveCharacterizationVolts(Voltage volts) {
        double outputVolts = volts.in(Volts);
        for (SwerveModule module : modules) {
            module.setDriveVoltage(outputVolts);
        }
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
        Optional<Pose3d> tag = Constants.Drivetrain.FieldLayout.getTagPose(tagId);
        if (tag.isEmpty()) return Optional.empty();
        Pose2d targetPose = tag.get().toPose2d().transformBy(new Transform2d(offset.unaryMinus(), theta));
        return Optional.of(targetPose);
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

            double forwardVelocity = Utils.deadband(visionForwardBackController.calculate(robotPose.getX(), targetPose.getX()), deadband);
            double sidewaysVelocity = Utils.deadband(visionSidewaysController.calculate(robotPose.getY(), targetPose.getY()), deadband);
            double angularVelocity = Utils.deadband(
                visionRotationsController.calculate(robotPose.getRotation().getRadians(), targetPose.getRotation().getRadians()),
                deadband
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

    public Command driveToPosePP(Pose2d targetPose) {
        return Commands.defer(() -> {
            if (!AutoBuilder.isConfigured()) {
                return Commands.none();
            }

            Pose2d robotPose = getPose();
            Translation2d delta = targetPose.getTranslation().minus(robotPose.getTranslation());
            double rotErrorDeg = Math.abs(targetPose.getRotation().minus(robotPose.getRotation()).getDegrees());

            if (delta.getNorm() < 0.05) {
                return rotErrorDeg >= 2.0 ? driveToPose(targetPose) : Commands.none();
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
        ctreSignals.refreshAll();

        for (CameraSetup camSetup : cameras) {
            PhotonCamera camera = camSetup.camera();
            PhotonPoseEstimator photonEstimator = camSetup.estimator();

            for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
                var visionEstimate = photonEstimator.estimateCoprocMultiTagPose(result);
                if (visionEstimate.isEmpty()) {
                    visionEstimate = photonEstimator.estimateLowestAmbiguityPose(result);
                }

                visionEstimate.ifPresent(estimate -> {
                    var targets = estimate.targetsUsed;
                    int tagCount = targets.size();
                    double singleTagAmbiguity = tagCount > 0 ? Math.abs(targets.get(0).getPoseAmbiguity()) : 1.0;
                    double cameraZHeight = Math.abs(estimate.estimatedPose.getZ());
                    Pose2d estPose = estimate.estimatedPose.toPose2d();
                    double xPose = estPose.getX();
                    double yPose = estPose.getY();
                    double distanceToCurrent = estPose.getTranslation().getDistance(poseEstimator.getEstimatedPosition().getTranslation());

                    field.getObject("vision pose").setPose(estPose);

                    boolean noTargets = tagCount == 0;
                    boolean highAmbiguity = tagCount == 1 && singleTagAmbiguity > 0.2;
                    boolean invalidHeight = cameraZHeight > 0.5;
                    boolean teleported = distanceToCurrent > Constants.Drivetrain.TeleportationFilterMeters
                        && hasReceivedVisionMeasurement
                        && DriverStation.isEnabled();
                    boolean outOfBounds =
                        xPose < 0 || xPose > Constants.Drivetrain.FieldLayout.getFieldLength() ||
                        yPose < 0 || yPose > Constants.Drivetrain.FieldLayout.getFieldWidth();

                    if (noTargets || highAmbiguity || invalidHeight || teleported || outOfBounds) {
                        return;
                    }

                    Matrix<N3, N1> stdDevs = getStdDevs(estimate, targets);
                    // Reject far single-tag estimates (> 4 m) before first-snap or fusion
                    if (stdDevs.get(0, 0) >= 1e9) {
                        return;
                    }

                    if (!hasReceivedVisionMeasurement) {
                        if (tagCount > 1 || Constants.USE_TEST_FIELD) {
                            poseEstimator.resetPose(estPose);
                            headingInitialized = true;
                        } else {
                            // Single-tag solve on real field: trust translation, preserve gyro/alliance heading
                            poseEstimator.resetTranslation(estPose.getTranslation());
                        }
                        hasReceivedVisionMeasurement = true;
                        return;
                    }

                    poseEstimator.addVisionMeasurement(estPose, estimate.timestampSeconds, stdDevs);
                    field.getObject("good vision pose").setPose(estPose);

                    double lag = Timer.getFPGATimestamp() - estimate.timestampSeconds;
                    SmartDashboard.putNumber("Vision/MeasurementLag_s", lag);
                });
            }
        }

        poseEstimator.update(getGyroscopeRotation(), getModulePositions());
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

    private void setHeadingOffset() {
        if (!headingInitialized
            && DriverStation.isDisabled()
            && DriverStation.getAlliance().isPresent()
            && !hasReceivedVisionMeasurement
        ) {
            poseEstimator.resetPosition(
                getGyroscopeRotation(),
                getModulePositions(),
                new Pose2d(getPose().getTranslation(), getFieldRotationTransform())
            );
            headingInitialized = true;
        }
    }

    private Matrix<N3, N1> getStdDevs(EstimatedRobotPose estimatedPose, List<PhotonTrackedTarget> targets) {
        var estStdDevs = Constants.Drivetrain.SingleTagStdDevs;
        int numTags = 0;
        double avgDist = 0;

        for (var target : targets) {
            var tagPose = Constants.Drivetrain.FieldLayout.getTagPose(target.getFiducialId());
            if (tagPose.isEmpty()) {
                continue;
            }
            numTags++;
            avgDist += tagPose
                .get()
                .toPose2d()
                .getTranslation()
                .getDistance(estimatedPose.estimatedPose.toPose2d().getTranslation());
        }

        if (numTags > 0) {
            avgDist /= numTags;
            if (numTags > 1) {
                estStdDevs = Constants.Drivetrain.MultiTagStdDevs;
            }
            if (numTags == 1 && avgDist > 4) {
                estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
            } else {
                estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
            }
        }

        return estStdDevs;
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
        IMU.reset();
        poseEstimator.resetPosition(new Rotation2d(), getModulePositions(), pose);
    }

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    private void resetPose(Pose2d pose) {
        if (!hasReceivedVisionMeasurement) {
            poseEstimator.resetPose(pose);
            headingInitialized = true;
        }
    }

    public Command resetVisionFilter() {
        return runOnce(() -> hasReceivedVisionMeasurement = false)
            .ignoringDisable(true)
            .withName("Reset Vision Filter");
    }

    public Command calibrate() {
        return parallel(
            runOnce(() -> System.out.println("Swerve calibration triggered")),
            modules[0].calibrate(),
            modules[1].calibrate(),
            modules[2].calibrate(),
            modules[3].calibrate()
        ).ignoringDisable(true).withName("Calibrating");
    }

    public void drive(ChassisSpeeds chassisSpeeds) {
        setModuleTargetStates(chassisSpeeds);
    }

    public void driveFieldRelative(ChassisSpeeds chassisSpeeds) {
        driveFieldRelative(chassisSpeeds, getGyroscopeRotation());
    }

    public void driveFieldRelative(ChassisSpeeds fieldSpeeds, Rotation2d heading) {
        double vx = translationXLimiter.calculate(fieldSpeeds.vxMetersPerSecond);
        double vy = translationYLimiter.calculate(fieldSpeeds.vyMetersPerSecond);
        double omega = rotationLimiter.calculate(fieldSpeeds.omegaRadiansPerSecond);

        ChassisSpeeds robotRelative = ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, heading);

        if (Constants.HAS_CANRANGE && crashAvoidance && getIsDetected() && robotRelative.vxMetersPerSecond > 0) {
            robotRelative.vxMetersPerSecond = 0;

            ChassisSpeeds fieldAfter = ChassisSpeeds.fromRobotRelativeSpeeds(robotRelative, heading);
            translationXLimiter.reset(fieldAfter.vxMetersPerSecond);
            translationYLimiter.reset(fieldAfter.vyMetersPerSecond);
        }

        setModuleTargetStates(robotRelative);
    }

    public void setModuleTargetStates(ChassisSpeeds chassisSpeeds) {
        chassisSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);
        desiredSpeedsPublisher.set(chassisSpeeds);
        SwerveModuleState[] targetStates = kinematics.toSwerveModuleStates(chassisSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, Constants.attainableMaxModuleSpeedMPS);
        for (int i = 0; i < modules.length; ++i) {
            modules[i].setTargetState(targetStates[i]);
        }
        // Publish after modules optimize and cosine-scale targetStates in place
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
        return kinematics.toChassisSpeeds(
            modules[0].getModuleState(),
            modules[1].getModuleState(),
            modules[2].getModuleState(),
            modules[3].getModuleState()
        );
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

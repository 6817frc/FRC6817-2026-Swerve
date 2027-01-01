// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.config.PIDConstants;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.BooleanArrayPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.util.WPIUtilJNI;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import frc.robot.Constants;
import frc.robot.Constants.DrivetrainConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.utils.LimelightHelpers;
import frc.robot.utils.Ports;
import frc.robot.utils.SwerveUtils;
import frc.robot.utils.Utils;

/**
 * The {@code SwerveDrivetrain} class contains fields and methods pertaining to
 * the function of the drivetrain.
 */
public class SwerveDrivetrain extends SubsystemBase {

	// convention: screw head pointing left/port side

	// calibration: manually move wheels so it's facing straight then record the
	// number below, deploy code then enable :)

	public static final double FRONT_LEFT_VIRTUAL_OFFSET_RADIANS = -1.077; // adjust as needed so that virtual (turn)
																			// position of wheel is zero when straight
	public static final double REAR_LEFT_VIRTUAL_OFFSET_RADIANS = -1.599; // adjust as needed so that virtual (turn)
																			// position of wheel is zero when straight

	public static final double FRONT_RIGHT_VIRTUAL_OFFSET_RADIANS = -1.398; // invert right(+ or - pi) // adjust as
																			// needed so that virtual (turn) position of
																			// wheel is zero when straight
	public static final double REAR_RIGHT_VIRTUAL_OFFSET_RADIANS = -2.179; // invert right(+ or- pi) // adjust as needed
																			// so that virtual (turn) position of wheel
																			// is zero when straight

	public static final int GYRO_ORIENTATION = -1; // might be able to merge with kGyroReversed
	public static final int GYRO_OFFSET = 90;

	// turn settings
	// NOTE: it might make sense to decrease the PID controller period below 0.02
	// sec (which is the period used by the main loop)
	static final double TURN_PID_CONTROLLER_PERIOD_SECONDS = .01; // 0.01 sec = 10 ms

	static final double MIN_TURN_PCT_OUTPUT = 0.1;
	static final double MAX_TURN_PCT_OUTPUT = 0.2;

	static final double TURN_PROPORTIONAL_GAIN = 0.001; // 0.01;
	static final double TURN_INTEGRAL_GAIN = 0.0;
	static final double TURN_DERIVATIVE_GAIN = 0.0; // 0.0001

	static final int DEGREE_THRESHOLD = 10; // 3;

	private final static int TURN_ON_TARGET_MINIMUM_COUNT = 10; // number of times/iterations we need to be on target to
																// really be on target
	// end turn settings

	// Create SwerveModules
	private final SwerveModule m_frontLeft = new SwerveModule(
			Ports.CAN.FRONT_LEFT_DRIVING,
			Ports.CAN.FRONT_LEFT_TURNING,
			Ports.Analog.FRONT_LEFT_TURNING_ABSOLUTE_ENCODER);

	private final SwerveModule m_frontRight = new SwerveModule(
			Ports.CAN.FRONT_RIGHT_DRIVING,
			Ports.CAN.FRONT_RIGHT_TURNING,
			Ports.Analog.FRONT_RIGHT_TURNING_ABSOLUTE_ENCODER);

	private final SwerveModule m_rearLeft = new SwerveModule(
			Ports.CAN.REAR_LEFT_DRIVING,
			Ports.CAN.REAR_LEFT_TURNING,
			Ports.Analog.REAR_LEFT_TURNING_ABSOLUTE_ENCODER);

	private final SwerveModule m_rearRight = new SwerveModule(
			Ports.CAN.REAR_RIGHT_DRIVING,
			Ports.CAN.REAR_RIGHT_TURNING,
			Ports.Analog.REAR_RIGHT_TURNING_ABSOLUTE_ENCODER);

	// The gyro sensor
	public final AHRS m_gyro = new AHRS(NavXComType.kMXP_SPI); // usign SPI by default, which is what we want.

	// Slew rate filter variables for controlling lateral acceleration
	private double m_currentRotation = 0.0;
	private double m_currentTranslationDir = 0.0;
	private double m_currentTranslationMag = 0.0;

	private SlewRateLimiter m_magLimiter = new SlewRateLimiter(DrivetrainConstants.MAGNITUDE_SLEW_RATE);
	private SlewRateLimiter m_rotLimiter = new SlewRateLimiter(DrivetrainConstants.ROTATIONAL_SLEW_RATE);
	private double m_prevTime = WPIUtilJNI.now() * 1e-6;

	// Odometry class for tracking robot pose
	SwerveDrivePoseEstimator m_odometry;

	LimelightHelpers.PoseEstimate mt1;

	StructPublisher<Pose2d> publisher = NetworkTableInstance.getDefault().getStructTopic("MyPose", Pose2d.struct)
			.publish();

	// Ideal position for goToL2Position
	public Pose2d idealPose = new Pose2d();

	// other variables
	private boolean isTurning; // indicates that the drivetrain is turning using the PID controller hereunder

	private int onTargetCountTurning; // counter indicating how many times/iterations we were on target

	private PIDController turnPidController; // the PID controller used to turn

	private RobotConfig config;

	// Offsets the jostick for overriding based on limelight
	private double xOffset;
	private double yOffset;
	private double turnOffset;

	private PIDController xOffsetPID = new PIDController(2.5, 0, 0.1);
	private PIDController yOffsetPID = new PIDController(2.5, 0, 0.1);
	private PIDController turnOffsetPID = new PIDController(4, 0, 0.1);

	private final DoublePublisher tagDistPub;
	private final StringPublisher mt1PosePub;
	private final StringPublisher idealPosePub;

	private final BooleanArrayPublisher isAtSetpointPub;
	private final DoublePublisher turnErrorPub;

	private final DoublePublisher xOffsetPub;
	private final DoublePublisher yOffsetPub;
	private final DoublePublisher turnOffsetPub;

	private final DoublePublisher FLTurnPositionPub;
	private final DoublePublisher FRTurnPositionPub;
	private final DoublePublisher BLTurnPositionPub;
	private final DoublePublisher BRTurnPositionPub;

	private final DoublePublisher imuYawPub;
	private final DoublePublisher imuPitchPub;
	private final DoublePublisher imuRollPub;

	/** Creates a new Drivetrain. */
	public SwerveDrivetrain() {
		NetworkTableInstance inst = NetworkTableInstance.getDefault();
		NetworkTable drivetrainTable = inst.getTable("drivetrain");
		NetworkTable aprilTagTable = inst.getTable("aprilTag");

		tagDistPub = aprilTagTable.getDoubleTopic("Tag Distance").publish();
		mt1PosePub = aprilTagTable.getStringTopic("mt1 pose").publish();
		idealPosePub = aprilTagTable.getStringTopic("Ideal Pose").publish();

		isAtSetpointPub = aprilTagTable.getBooleanArrayTopic("Is At Setpoint").publish();
		turnErrorPub = aprilTagTable.getDoubleTopic("Turn Error").publish();

		xOffsetPub = aprilTagTable.getDoubleTopic("X Offset").publish();
		yOffsetPub = aprilTagTable.getDoubleTopic("Y Offset").publish();
		turnOffsetPub = aprilTagTable.getDoubleTopic("Turn Offset").publish();

		FLTurnPositionPub = drivetrainTable.getDoubleTopic("FL Turning Position").publish();
		FRTurnPositionPub = drivetrainTable.getDoubleTopic("FR Turning Position").publish();
		BLTurnPositionPub = drivetrainTable.getDoubleTopic("BL Turning Position").publish();
		BRTurnPositionPub = drivetrainTable.getDoubleTopic("BR Turning Position").publish();

		imuYawPub = drivetrainTable.getDoubleTopic("IMU Yaw").publish();
		imuPitchPub = drivetrainTable.getDoubleTopic("IMU Pitch").publish();
		imuRollPub = drivetrainTable.getDoubleTopic("IMU Roll").publish();

		// set virtual position for absolute encoder
		m_frontLeft.calibrateVirtualPosition(FRONT_LEFT_VIRTUAL_OFFSET_RADIANS);
		m_frontRight.calibrateVirtualPosition(FRONT_RIGHT_VIRTUAL_OFFSET_RADIANS);
		m_rearLeft.calibrateVirtualPosition(REAR_LEFT_VIRTUAL_OFFSET_RADIANS);
		m_rearRight.calibrateVirtualPosition(REAR_RIGHT_VIRTUAL_OFFSET_RADIANS);
		// resets relative encoders
		m_frontLeft.resetEncoders();
		m_frontRight.resetEncoders();
		m_rearLeft.resetEncoders();
		m_rearRight.resetEncoders();

		// sets initial pose arbitrarily
		// Note: the field coordinate system (or global coordinate system) is an
		// absolute coordinate system where a point on the field is designated as the
		// origin.
		// Positive theta is in the counter-clockwise direction, and the positive x-axis
		// points away from your alliance’s driver station wall,
		// and the positive y-axis is perpendicular and to the left of the positive
		// x-axis.
		Translation2d initialTranslation = FieldConstants.FIELD_CENTER;
		Rotation2d initialRotation = new Rotation2d();
		Pose2d initialPose = new Pose2d(initialTranslation, initialRotation);

		m_odometry = new SwerveDrivePoseEstimator(
				DrivetrainConstants.DRIVE_KINEMATICS,
				Rotation2d.fromDegrees(GYRO_ORIENTATION * m_gyro.getAngle()),
				new SwerveModulePosition[] {
						m_frontLeft.getPosition(),
						m_frontRight.getPosition(),
						m_rearLeft.getPosition(),
						m_rearRight.getPosition()
				},
				initialPose,
				VecBuilder.fill(0.01, 0.01, 0.01), // how much to trust the swerve (lower values = trust swerve more)
				VecBuilder.fill(0.5, 0.5, 0.5) // how much to trust the camera (lower values = trust camera more)
		);

		xOffsetPID.setTolerance(0.05);
		yOffsetPID.setTolerance(0.05);
		turnOffsetPID.setTolerance(0.05);

		turnOffsetPID.enableContinuousInput(-3.14, 3.14);

		// creates a PID controller
		turnPidController = new PIDController(TURN_PROPORTIONAL_GAIN, TURN_INTEGRAL_GAIN, TURN_DERIVATIVE_GAIN);

		turnPidController.enableContinuousInput(-180, 180); // because -180 degrees is the same as 180 degrees (needs
															// input range to be defined first)
		turnPidController.setTolerance(DEGREE_THRESHOLD); // n degree error tolerated

		try {
			config = RobotConfig.fromGUISettings();
		} catch (Exception e) {
			e.printStackTrace();
		}

		DoublePublisher wheelRadiusMetersPub = drivetrainTable.getDoubleTopic("wheelRadiusMeters").publish();
		wheelRadiusMetersPub.set(config.moduleConfig.wheelRadiusMeters);
		wheelRadiusMetersPub.close();

		DoublePublisher driverCurrentLimitPub = drivetrainTable.getDoubleTopic("driveCurrentLimit").publish();
		driverCurrentLimitPub.set(config.moduleConfig.driveCurrentLimit);
		driverCurrentLimitPub.close();

		AutoBuilder.configure(
				this::getPose, // Robot pose supplier
				this::resetOdometry, // Method to reset odometry (will be called if your auto has a starting pose)
				this::getChassisSpeeds, // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
				(chassisSpeeds) -> setChassisSpeeds(chassisSpeeds), // Method that will drive the robot given ROBOT
																	// RELATIVE ChassisSpeeds. Also optionally
																	// outputs individual module feedforwards
				new PPHolonomicDriveController( // PPHolonomicController is the built in path following controller for
												// holonomic drive trains
						new PIDConstants(Constants.AutoConstants.TRANSLATION_HOLONOMIC_CONTROLLER_P,
								Constants.AutoConstants.TRANSLATION_HOLONOMIC_CONTROLLER_I,
								Constants.AutoConstants.TRANSLATION_HOLONOMIC_CONTROLLER_D), // (SwerveModuleConstants.DRIVING_P,
						// SwerveModuleConstants.DRIVING_I,
						// SwerveModuleConstants.DRIVING_D),
						// // Translation
						// PID constants
						new PIDConstants(Constants.AutoConstants.ROTATION_HOLONOMIC_CONTROLLER_P,
								Constants.AutoConstants.ROTATION_HOLONOMIC_CONTROLLER_I,
								Constants.AutoConstants.ROTATION_HOLONOMIC_CONTROLLER_D)// (SwerveModuleConstants.TURNING_P,
				// SwerveModuleConstants.TURNING_I,
				// SwerveModuleConstants.TURNING_D)
				// // Rotation PID
				// constants
				),
				config, // The robot configuration
				() -> {
					// Boolean supplier that controls when the path will be mirrored for the red
					// alliance
					// This will flip the path being followed to the red side of the field.
					// THE ORIGIN WILL REMAIN ON THE BLUE SIDE

					var alliance = DriverStation.getAlliance();
					if (alliance.isPresent()) {
						return alliance.get() == DriverStation.Alliance.Red;
					}
					return false;
				},
				this // Reference to this subsystem to set requirements
		);

		zeroHeading(); // resets gyro
	}

	@Override
	public void periodic() {
		// Update the odometry in the periodic block
		m_odometry.updateWithTime(
				Timer.getFPGATimestamp(),
				Rotation2d.fromDegrees(GYRO_ORIENTATION * m_gyro.getAngle()),
				new SwerveModulePosition[] {
						m_frontLeft.getPosition(),
						m_frontRight.getPosition(),
						m_rearLeft.getPosition(),
						m_rearRight.getPosition()
				});

		updateVisionMeasurement();
		calculateTurnAngleUsingPidController();

		publisher.set(getPose());

		FLTurnPositionPub.set(m_frontLeft.getTurningAbsoluteEncoder().getPosition());
		FRTurnPositionPub.set(m_frontRight.getTurningAbsoluteEncoder().getPosition());
		BLTurnPositionPub.set(m_rearLeft.getTurningAbsoluteEncoder().getPosition());
		BRTurnPositionPub.set(m_rearRight.getTurningAbsoluteEncoder().getPosition());

		imuYawPub.set(m_gyro.getYaw());
		imuPitchPub.set(m_gyro.getPitch());
		imuRollPub.set(m_gyro.getRoll());
	}

	private void updateVisionMeasurement() {
		mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight-front");
		boolean doRejectUpdate = false;
		if (mt1 == null)
			return;

		if (mt1.tagCount == 1 && mt1.rawFiducials.length == 1) {
			if (mt1.rawFiducials[0].ambiguity > .7) {
				doRejectUpdate = true;
			}
			if (mt1.rawFiducials[0].distToCamera > 5) {
				doRejectUpdate = true;
			}
		}

		if (mt1.tagCount == 0) {
			doRejectUpdate = true;
		}

		if (!doRejectUpdate) {
			m_odometry.addVisionMeasurement(
					mt1.pose,
					mt1.timestampSeconds);

		}
		// LimelightHelpers.printPoseEstimate(mt1);
		tagDistPub.set(mt1.avgTagDist);
		mt1PosePub.set(mt1.pose.toString());
	}

	/**
	 * Returns the currently-estimated pose of the robot.
	 *
	 * @return The pose.
	 */
	public Pose2d getPose() {
		return m_odometry.getEstimatedPosition();
	}

	/**
	 * Resets the odometry to the specified pose.
	 *
	 * @param pose The pose to which to set the odometry.
	 */
	public void resetOdometry(Pose2d pose) {
		m_odometry.resetPosition(
				Rotation2d.fromDegrees(GYRO_ORIENTATION * m_gyro.getAngle()),
				new SwerveModulePosition[] {
						m_frontLeft.getPosition(),
						m_frontRight.getPosition(),
						m_rearLeft.getPosition(),
						m_rearRight.getPosition()
				},
				pose);
	}

	/**
	 * Method to drive the robot using joystick info.
	 *
	 * @param xSpeed        Speed of the robot in the x direction (forward).
	 * @param ySpeed        Speed of the robot in the y direction (sideways).
	 * @param rot           Angular rate of the robot.
	 * @param fieldRelative Whether the provided x and y speeds are relative to the
	 *                      field.
	 * @param rateLimit     Whether to enable rate limiting for smoother control.
	 * @param autoMove      If enabled move to the specified x, y cords
	 * @param autoTurn      If enabled turn to the desired degrees
	 */
	public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean rateLimit,
			boolean autoMove, boolean autoTurn) {

		idealPosePub.set(idealPose.toString());
		double xSpeedCommanded;
		double ySpeedCommanded;

		if (rateLimit) {
			// Convert XY to polar for rate limiting
			double inputTranslationDir = Math.atan2(ySpeed, xSpeed);
			double inputTranslationMag = Math.sqrt(Math.pow(xSpeed, 2) + Math.pow(ySpeed, 2));

			// Calculate the direction slew rate based on an estimate of the lateral
			// acceleration
			double directionSlewRate;

			if (m_currentTranslationMag != 0.0) {
				directionSlewRate = Math.abs(DrivetrainConstants.DIRECTION_SLEW_RATE / m_currentTranslationMag);
			} else {
				directionSlewRate = 500.0; // some high number that means the slew rate is effectively instantaneous
			}

			double currentTime = WPIUtilJNI.now() * 1e-6;
			double elapsedTime = currentTime - m_prevTime;
			double angleDif = SwerveUtils.AngleDifference(inputTranslationDir, m_currentTranslationDir);

			if (angleDif < 0.45 * Math.PI) {
				m_currentTranslationDir = SwerveUtils.StepTowardsCircular(m_currentTranslationDir, inputTranslationDir,
						directionSlewRate * elapsedTime);
				m_currentTranslationMag = m_magLimiter.calculate(inputTranslationMag);
			} else if (angleDif > 0.85 * Math.PI) {
				if (m_currentTranslationMag > 1e-4) { // some small number to avoid floating-point errors with equality
														// checking
					// keep currentTranslationDir unchanged
					m_currentTranslationMag = m_magLimiter.calculate(0.0);
				} else {
					m_currentTranslationDir = SwerveUtils.WrapAngle(m_currentTranslationDir + Math.PI);
					m_currentTranslationMag = m_magLimiter.calculate(inputTranslationMag);
				}
			} else {
				m_currentTranslationDir = SwerveUtils.StepTowardsCircular(m_currentTranslationDir, inputTranslationDir,
						directionSlewRate * elapsedTime);
				m_currentTranslationMag = m_magLimiter.calculate(0.0);
			}

			m_prevTime = currentTime;

			xSpeedCommanded = m_currentTranslationMag * Math.cos(m_currentTranslationDir);
			ySpeedCommanded = m_currentTranslationMag * Math.sin(m_currentTranslationDir);
			m_currentRotation = m_rotLimiter.calculate(rot);

		} else {
			xSpeedCommanded = xSpeed;
			ySpeedCommanded = ySpeed;
			m_currentRotation = rot;
		}

		Pose2d currentPose = getPose();

		isAtSetpointPub.set(new boolean[] {
				xOffsetPID.atSetpoint(),
				yOffsetPID.atSetpoint(),
				turnOffsetPID.atSetpoint()
		});

		turnErrorPub.set(turnOffsetPID.getError());

		xOffset = xOffsetPID.calculate(currentPose.getX());
		yOffset = yOffsetPID.calculate(currentPose.getY());
		turnOffset = turnOffsetPID.calculate(currentPose.getRotation().getRadians());

		xOffset = Utils.clamp(xOffset, -2, 2);
		yOffset = Utils.clamp(yOffset, -2, 2);
		turnOffset = Utils.clamp(turnOffset, -4, 4);

		xOffsetPub.set(xOffset);
		yOffsetPub.set(yOffset);
		turnOffsetPub.set(turnOffset);

		// Convert the commanded speeds into the correct units for the drivetrain
		double xSpeedDelivered = xSpeedCommanded * DrivetrainConstants.MAX_SPEED_METERS_PER_SECOND;
		double ySpeedDelivered = ySpeedCommanded * DrivetrainConstants.MAX_SPEED_METERS_PER_SECOND;
		double rotDelivered = m_currentRotation * DrivetrainConstants.MAX_ANGULAR_SPEED_RADIANS_PER_SECOND;

		ChassisSpeeds speeds = fieldRelative
				? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered,
						Rotation2d.fromDegrees(GYRO_ORIENTATION * m_gyro.getAngle()))
				: new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered);

		if (autoMove)
			speeds = speeds.plus(ChassisSpeeds.fromFieldRelativeSpeeds(
					xOffsetPID.atSetpoint() ? 0 : xOffset,
					yOffsetPID.atSetpoint() ? 0 : yOffset,
					0,
					currentPose.getRotation()));

		if (autoTurn)
			speeds = speeds.plus(ChassisSpeeds.fromFieldRelativeSpeeds(
					0,
					0,
					turnOffsetPID.atSetpoint() ? 0 : turnOffset,
					currentPose.getRotation()));

		var swerveModuleStates = DrivetrainConstants.DRIVE_KINEMATICS.toSwerveModuleStates(speeds);

		SwerveDriveKinematics.desaturateWheelSpeeds(
				swerveModuleStates, DrivetrainConstants.MAX_SPEED_METERS_PER_SECOND);

		m_frontLeft.setDesiredState(swerveModuleStates[0]);
		m_frontRight.setDesiredState(swerveModuleStates[1]);
		m_rearLeft.setDesiredState(swerveModuleStates[2]);
		m_rearRight.setDesiredState(swerveModuleStates[3]);
	}

	public void drive(double xSpeed, double ySpeed, double angularSpeed) {
		this.drive(xSpeed, ySpeed, angularSpeed, true, false, false, false);
	}

	public void driveRobotRelative(ChassisSpeeds speeds) {
		this.drive(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond, false, true,
				false, false);
	}

	public void pointTowardPose() {

	}

	/**
	 * Set the ideal pose based on tag
	 * 
	 * @param id The tag id
	 */
	public void setPoseFromTag() {
		if (mt1 == null || mt1.tagCount == 0)
			return;
		int id = mt1.rawFiducials[0].id;
		switch (id) {
			// case 7:
			// idealPose = new Pose2d(13.465, 1.638, Rotation2d.fromDegrees(-90));
			// // [13.46527421071163, 1.6380132212596628, -91.04776389939921]
			// break;
			// case 5:
			// case 8:
			// idealPose = new Pose2d(13.687, 2.104, Rotation2d.fromDegrees(-50));
			// // [13.687315108156406, 2.1035879231131234, -49.58318706509744]
			// break;
			// case 16:
			// idealPose = new Pose2d(16.016, 2.572, Rotation2d.fromDegrees(-100));
			// // Ideal pose: [16.016096044988895, 2.572107402482555, -100.88675058580691]
			// break;
			default:
				idealPose = null;
		}

		if (idealPose != null) {
			xOffsetPID.setSetpoint(idealPose.getX());
			yOffsetPID.setSetpoint(idealPose.getY());
			turnOffsetPID.setSetpoint(idealPose.getRotation().getRadians());
		}
	}

	public void setIdealPose(Pose2d pose, boolean flipForBlue) {
		idealPose = flipForBlue ? Utils.redToAllianceSpecific(pose) : pose;

		xOffsetPID.setSetpoint(idealPose.getX());
		yOffsetPID.setSetpoint(idealPose.getY());
		turnOffsetPID.setSetpoint(idealPose.getRotation().getRadians());
	}

	public void setIdealRotation(Rotation2d rotation) {
		idealPose = new Pose2d(Translation2d.kZero, rotation);
		turnOffsetPID.setSetpoint(rotation.getRadians());
	}

	/**
	 * Sets the wheels into an X formation to prevent movement.
	 */
	public void setX() {
		m_frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
		m_frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
		m_rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
		m_rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
	}

	/**
	 * Sets the swerve ModuleStates.
	 *
	 * @param desiredStates The desired SwerveModule states.
	 */
	public void setModuleStates(SwerveModuleState[] desiredStates) {
		SwerveDriveKinematics.desaturateWheelSpeeds(
				desiredStates, DrivetrainConstants.MAX_SPEED_METERS_PER_SECOND);

		m_frontLeft.setDesiredState(desiredStates[0]);
		m_frontRight.setDesiredState(desiredStates[1]);
		m_rearLeft.setDesiredState(desiredStates[2]);
		m_rearRight.setDesiredState(desiredStates[3]);
	}

	/**
	 * Resets the drive encoders to currently read a position of 0 and seeds the
	 * turn encoders using the absolute encoders.
	 */
	public void resetEncoders() {
		m_frontLeft.resetEncoders();
		m_frontRight.resetEncoders();
		m_rearLeft.resetEncoders();
		m_rearRight.resetEncoders();
	}

	public ChassisSpeeds getChassisSpeeds() {
		return DrivetrainConstants.DRIVE_KINEMATICS.toChassisSpeeds(
				// supplier for chassisSpeed, order of motors need to be the same as the
				// consumer of ChassisSpeed
				m_frontLeft.getState(),
				m_frontRight.getState(),
				m_rearLeft.getState(),
				m_rearRight.getState());
	}

	public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
		setModuleStates(
				DrivetrainConstants.DRIVE_KINEMATICS.toSwerveModuleStates(chassisSpeeds));
	}

	/** Zeroes the heading of the robot. */
	public void zeroHeading() {
		m_gyro.reset();
		m_gyro.setAngleAdjustment((0 + GYRO_OFFSET) % 360);
	}

	public void oppositeHeading() {
		m_gyro.reset();
		m_gyro.setAngleAdjustment((180 + GYRO_OFFSET) % 360);
	}

	public void blueLeftSubHeading() {
		m_gyro.reset();
		m_gyro.setAngleAdjustment((300 + GYRO_OFFSET) % 360);
	}

	public void blueRightSubHeading() {
		m_gyro.reset();
		m_gyro.setAngleAdjustment((60 + GYRO_OFFSET) % 360);
	}

	public void redLeftSubHeading() {
		m_gyro.reset();
		m_gyro.setAngleAdjustment((300 + GYRO_OFFSET) % 360);
	}

	public void redRightSubHeading() {
		m_gyro.reset();
		m_gyro.setAngleAdjustment((60 + GYRO_OFFSET) % 360);
	}

	public void stop() {
		drive(0, 0, 0, false, false, false, false);

		isTurning = false;
	}

	/**
	 * in dash
	 * Returns the heading of the robot.
	 *
	 * @return the robot's heading in degrees, from -180 to 180
	 */
	public double getHeading() {
		return Rotation2d.fromDegrees(-1 * GYRO_ORIENTATION * m_gyro.getAngle()).getDegrees();
	}

	/**
	 * Returns the turn rate of the robot.
	 *
	 * @return The turn rate of the robot, in degrees per second
	 */
	public double getTurnRate() {
		return m_gyro.getRate() * (DrivetrainConstants.kGyroReversed ? -1.0 : 1.0);
	}

	public AHRS getImu() {
		return m_gyro;
	}

	public boolean isTurning() {
		return isTurning;
	}

	// this method needs to be paired with checkTurnAngleUsingPidController()
	public void turnAngleUsingPidController(double angle) {
		// switches to percentage vbus
		stop(); // resets state

		double heading = getHeading() - angle;

		// System.out.println("requested heading " + heading);

		turnPidController.setSetpoint(heading); // sets the heading

		turnPidController.reset(); // resets controller

		isTurning = true;
		onTargetCountTurning = 0;
		// isReallyStalled = false;
		// stalledCount = 0;
	}

	public void calculateTurnAngleUsingPidController() {
		if (isTurning) {

			// System.out.println("current heading: " + getHeading());

			double output = MathUtil.clamp(turnPidController.calculate(getHeading()), -MAX_TURN_PCT_OUTPUT,
					MAX_TURN_PCT_OUTPUT);
			pidWriteRotation(output);
		}
	}

	// This method checks that we are within target up to ON_TARGET_MINIMUM_COUNT
	// times
	// It relies on its own counter
	public boolean tripleCheckTurnAngleUsingPidController() {
		if (isTurning) {
			boolean isOnTarget = turnPidController.atSetpoint();

			if (isOnTarget) { // if we are on target in this iteration
				onTargetCountTurning++; // we increase the counter
			} else { // if we are not on target in this iteration
				if (onTargetCountTurning > 0) { // even though we were on target at least once during a previous
												// iteration
					onTargetCountTurning = 0; // we reset the counter as we are not on target anymore
					System.out.println("Triple-check failed (turning).");
				} else {
					// we are definitely turning
				}
			}

			if (onTargetCountTurning > TURN_ON_TARGET_MINIMUM_COUNT) { // if we have met the minimum
				isTurning = false;
			}

			if (!isTurning) {
				System.out.println("You have reached the target (turning).");
				stop();
			}
		}
		return isTurning;
	}

	public void pidWriteRotation(double output) {

		// System.out.println("position error: " +
		// turnPidController.getPositionError());
		// System.out.println("raw output: " + output);

		// calling disable() on controller will force a call to pidWrite with zero
		// output
		// which we need to handle by not doing anything that could have a side effect
		if (output != 0 && Math.abs(turnPidController.getError()) < DEGREE_THRESHOLD) {
			output = 0;
		}
		if (output != 0 && Math.abs(output) < MIN_TURN_PCT_OUTPUT) {
			output = Math.signum(output) * MIN_TURN_PCT_OUTPUT;
		}

		// System.out.println("output: " + output);

		drive(0, 0, output, false, false, false, false);
	}

}
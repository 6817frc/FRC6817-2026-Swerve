// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.ResetMode;

import frc.robot.Constants.FieldConstants;
import frc.robot.utils.Ports;
import frc.robot.utils.Utils;

public class Shooter extends SubsystemBase {

  // These are the motors used in this subsystem
  public final SparkMax m_shooterLaunchLead;
  public final SparkMax m_shooterLaunchFollow;
  public final SparkMax m_shooterTilt;
  public final SparkMax m_shooterIndexer;
  public final SparkClosedLoopController tiltPID;
  public final AbsoluteEncoder tiltEncoder;

  private final DoublePublisher distancePub;
  private final DoublePublisher launchAnglePub;
  private final DoublePublisher launchSpeedPub;
  private final DoublePublisher tiltEncoderPub;
  private final DoublePublisher indexerOutputCurrentPub;

  /** Creates a new Shooter. */
  public Shooter() {

    // This sets the configuration for the motor launching the fuel
    m_shooterLaunchLead = new SparkMax(Ports.CAN.shooterLaunchLead, MotorType.kBrushless);
    SparkMaxConfig launchConfigLead = new SparkMaxConfig();
    launchConfigLead.inverted(false).idleMode(IdleMode.kCoast);

    // This sets the configuration for the following motor launching the fuel
    m_shooterLaunchFollow = new SparkMax(Ports.CAN.shooterLaunchFollow, MotorType.kBrushless);
    SparkMaxConfig launchConfigFollow = new SparkMaxConfig();
    launchConfigFollow.follow(m_shooterLaunchLead, true).idleMode(IdleMode.kCoast);

    // This sets the configuration for the motor tilting the head of the shooter
    m_shooterTilt = new SparkMax(Ports.CAN.shooterTilt, MotorType.kBrushless);
    SparkMaxConfig tiltConfig = new SparkMaxConfig();
    tiltConfig.inverted(false).idleMode(IdleMode.kBrake);
    tiltConfig.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .pid(3, 0, 0).maxOutput(0.5).minOutput(-0.5);
    tiltPID = m_shooterTilt.getClosedLoopController();
    tiltEncoder = m_shooterTilt.getAbsoluteEncoder();

    // This sets the configuration for the indexer feeding into the shooter
    m_shooterIndexer = new SparkMax(Ports.CAN.shooterIndex, MotorType.kBrushless);
    SparkMaxConfig indexConfig = new SparkMaxConfig();
    indexConfig.inverted(false).idleMode(IdleMode.kBrake);

    m_shooterLaunchLead.configure(launchConfigLead, ResetMode.kNoResetSafeParameters,
        com.revrobotics.PersistMode.kNoPersistParameters);
    m_shooterLaunchFollow.configure(launchConfigFollow, ResetMode.kNoResetSafeParameters,
        com.revrobotics.PersistMode.kNoPersistParameters);
    m_shooterTilt.configure(tiltConfig, ResetMode.kNoResetSafeParameters,
        com.revrobotics.PersistMode.kNoPersistParameters);
    m_shooterIndexer.configure(indexConfig, ResetMode.kNoResetSafeParameters,
        com.revrobotics.PersistMode.kNoPersistParameters);
    
    NetworkTable table = NetworkTableInstance.getDefault().getTable("Shooter");
    distancePub = table.getDoubleTopic("Distance to hub").publish();
    launchAnglePub = table.getDoubleTopic("Launch Angle").publish();
    launchSpeedPub = table.getDoubleTopic("Launch Speed").publish();
    tiltEncoderPub = table.getDoubleTopic("Shooter Hood").publish();
    indexerOutputCurrentPub = table.getDoubleTopic("Indexer Output Current").publish();
  }

  /* Variables for the shooter functions */
  double launchSpeed = 0.587;
  double launchPos = 0.75;
  double indexVel = 0.6;
  double slowIndexVel = 0.4;

  /* Functions for launching movements */

  /** launch fuel at specified speed (-1.0 to 1.0) */
  public void shoot(double speed) {
    m_shooterLaunchLead.set(speed);
  }

  /**
   * launch fuel with speed in meters per second
   */
  public void shootMeterPerSecond(double speed) {
    // 0.146725x-0.375426
    shoot(0.14 * speed - 0.425); // Convert m/s into power
  }

  /** launch fuel based on distance from hub */
  public void shoot(Pose2d botPose) {
    Pose2d hubPose = Utils.redToAllianceSpecific(new Pose2d(FieldConstants.RED_HUB, new Rotation2d()));

    double distance = Math
        .sqrt(Math.pow(hubPose.getX() - botPose.getX(), 2) + Math.pow(hubPose.getY() - botPose.getY(), 2));

    // 90.23629*x^{-0.280692}
    double launchAngle = Math.min(90 * Math.pow(distance, -0.28), 65);

    // 0.545238x+5.57024
    double launchSpeed = Math.max(0.54 * distance + 5.6, 6.9);

    distancePub.set(distance);
    launchAnglePub.set(launchAngle);
    launchSpeedPub.set(launchSpeed);

    setLaunchAngle(launchAngle);
    shootMeterPerSecond(launchSpeed);
  }

  public void outreachShoot(double angle, double velocity) {
    double position = 0.024 * angle - 0.8;
    position = Utils.clamp(position, 0.3, 0.75);
    tiltPID.setSetpoint(position, ControlType.kPosition);

    shoot(0.076 * velocity + 0.047); // Convert m/s into power
  }

  // keep shooter moving so its easier to startup when needed
  public void idleShoot() {
    shoot(0.3);
  }

  /** launch fuel at a predifined speed */
  public void shoot() {
    shoot(launchSpeed);
  }

  // moves launcher backwards
  public void returnFuel() {
    m_shooterLaunchLead.set(-launchSpeed);
  }

  /** stops all launcher movement */
  public void stopLaunch() {
    m_shooterLaunchLead.set(0);
  }

  /* Functions for tilting the launch head */

  // moves to launch position
  public void moveToLaunchPos() {
    tiltPID.setSetpoint(launchPos, ControlType.kPosition);
  }

  /**
   * 
   * @param angle the angle to set the shooter to in degrees (0 is straight
   *              forward)
   */
  public void setLaunchAngle(double angle) {
    // 0.024x-0.8
    double position = 0.024 * angle - 0.8;
    position = Utils.clamp(position, 0.3, 0.75);
    tiltPID.setSetpoint(position, ControlType.kPosition);
  }

  public void moveHood(double speed) {
    if (speed != 0)
      tiltPID.setSetpoint(tiltPID.getSetpoint() + speed * 0.0000000000000000001, ControlType.kPosition);

    // tiltPID.setSetpoint(Utils.clamp(tiltPID.getSetpoint(), 0.2, 0.75),
    // ControlType.kPosition);
  }

  // stops the head from tilting
  public void stopTilt() {
    tiltPID.setSetpoint(tiltEncoder.getPosition(), ControlType.kPosition);
  }

  /* Functions for the indexer to move */

  // moves the fuel into the shooter
  public void inIndex() {
    m_shooterIndexer.set(-indexVel);
  }

  // moves the fuel out of the shooter
  public void outIndex() {
    m_shooterIndexer.set(slowIndexVel);
  }

  // stops indexer
  public void stopIndex() {
    m_shooterIndexer.set(0);
  }

  @Override
  public void periodic() {
    tiltEncoderPub.set(tiltEncoder.getPosition());
    indexerOutputCurrentPub.set(m_shooterIndexer.getOutputCurrent());
  }
}

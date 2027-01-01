// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.subsystems.SwerveDrivetrain;
import frc.robot.utils.Ports;
import frc.robot.utils.Utils;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.OutreachTargetingConstants;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.auto.NamedCommands;

import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Debug;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

  public static final double JOYSTICK_AXIS_THRESHOLD = 0.05;

  public final SwerveDrivetrain drivetrain = new SwerveDrivetrain();
  public final Intake intake = new Intake();
  public final Shooter shooter = new Shooter();
  public final Debug debug = new Debug();

  public final Field2d field = new Field2d();

  public final SendableChooser<Integer> autoChooser = new SendableChooser<>();

  private double speedMult = 0.75;
  private double triggerThreshold = 0.05;

  private boolean useAutoDrive = false;
  private boolean useAutoTurn = false;

  // Allow the copilot controller to move the robot, for use in outreach mode
  private boolean useCopilot = false;

  private boolean useOutreachTargetEditing = false;
  private Pose3d outreachTarget = new Pose3d();
  private double idealMaxHeight = 1.5;

  // Variables for the outreach target shooting calculations
  /**
   * The min of the max height and target height
   */
  private double calculatedMaxHeight = 1.5;
  /**
   * The horizontal distance from the robot to the outreachTarget
   */
  private double outreachTargetDistance = 0.0;
  /**
   * The unclamped height at the target x without gravity
   */
  private double idealStraightLineHeight = 0.0;
  /**
   * The square of the unclamped height at the target x without gravity
   */
  private double idealStraightLineHeightSq = 0.0;
  /**
   * The unclamped inverse of the time to reach the straightLineHeight
   *
   * This number is then multiplied by a square distance to get a square velocity
   */
  private double idealInverseTimeSquared = 0.0;
  /**
   * The clamped height at the target x without gravity
   */
  private double straightLineHeight = 0.0;
  /**
   * The square of the clamped height at the target x without gravity
   */
  private double straightLineHeightSq = 0.0;
  /**
   * The clamped inverse of the time to reach the straightLineHeight
   *
   * This number is then multiplied by a square distance to get a square velocity
   */
  private double inverseTimeSquared = 0.0;
  /**
   * The slope of the unclamped launch angle
   */
  private double idealLaunchSlope = 0.0;
  private double launchAngle = 0.0;
  private double launchVelocity = 0.0;

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController driverController = new CommandXboxController(Ports.USB.DRIVER_GAMEPAD);
  private final CommandXboxController copilotController = new CommandXboxController(Ports.USB.COPILOT_GAMEPAD);

  private double leftStickX = 0;
  private double leftStickY = 0;
  private double rightStickX = 0;

  private DoubleEntry manualLaunchSpeedPub;
  private DoublePublisher speedMultPub;
  private StringPublisher outreachTargetPub;
  private DoublePublisher maxHeightPub;
  private DoubleArrayPublisher minValuesPub;
  private DoubleArrayPublisher midValuesPub;
  private DoubleArrayPublisher maxValuesPub;
  private DoublePublisher outreachLaunchAnglePub;
  private DoublePublisher outreachLaunchSpeedPub;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    NetworkTable table = NetworkTableInstance.getDefault().getTable("dashboard");
    manualLaunchSpeedPub = table.getDoubleTopic("Manual Launch Speed").getEntry(0.6);
    manualLaunchSpeedPub.set(0.6);
    speedMultPub = table.getDoubleTopic("Speed Mult").publish();
    outreachTargetPub = table.getStringTopic("Outreach Target").publish();
    maxHeightPub = table.getDoubleTopic("Max Height").publish();
    minValuesPub = table.getDoubleArrayTopic("min values").publish();
    midValuesPub = table.getDoubleArrayTopic("mid values").publish();
    maxValuesPub = table.getDoubleArrayTopic("max values").publish();
    outreachLaunchAnglePub = table.getDoubleTopic("Outreach Launch Angle").publish();
    outreachLaunchSpeedPub = table.getDoubleTopic("Outreach Launch Speed").publish();
    
    configureDefaultCommands();
    // Configure the controller bindings
    configureMainBindings();
    // Add auto chooser to the dashboard
    configureAutoChooser();
    // Configure commands for use in path planner
    configureAutoCommands();

    SmartDashboard.putData("Swerve Odometry", field);
    PathPlannerLogging.setLogTargetPoseCallback((pose) -> {
      field.getObject("target pose").setPose(pose);
    });
  }

  private void configureDefaultCommands() {
    drivetrain.setDefaultCommand(new RunCommand(() -> {
      getDriveValues();
      drivetrain.drive(-leftStickX, leftStickY, -rightStickX, true, false, useAutoDrive, useAutoTurn);
      field.setRobotPose(drivetrain.getPose());
    }, drivetrain));
    debug.setDefaultCommand(new RunCommand(() -> {
      switch (debug.checkControllerBindingsUpdate()) {
        case NONE:
          break;
        case MAIN:
          configureMainBindings();
          break;
        case OUTREACH:
          configureOutreachBindings();
          break;
      }
    }, debug));
  }

  public void configureMainBindings() {
    CommandScheduler.getInstance().getActiveButtonLoop().clear();

    /* --------------------------- Driver Controller --------------------------- */

    // driverController.x() // button:X - Set the pose based on tag
    // .onTrue(Commands.runOnce(() -> {
    // drivetrain.setPoseFromTag();
    // useAutoDrive = true;
    // useAutoTurn = true;
    // }))
    // .onFalse(Commands.runOnce(() -> {
    // useAutoDrive = false;
    // useAutoTurn = false;
    // }));

    driverController.y().onTrue(Commands.runOnce(() -> drivetrain.zeroHeading())); // button:Y - Reset field orientation

    // Point toward the center of the hub
    driverController.a()
        .whileTrue(Commands.run(() -> {
          drivetrain.setIdealRotation(Utils.directionToPose(drivetrain.getPose(),
              Utils.redToAllianceSpecific(new Pose2d(FieldConstants.RED_HUB, new Rotation2d()))));
          useAutoTurn = true;
        }))
        .onFalse(Commands.runOnce(() -> useAutoTurn = false));

    driverController.b()
        .onTrue(Commands.runOnce(() -> intake.intakeFuel()))
        .onFalse(Commands.runOnce(() -> intake.stopWheels()));

    driverController.x()
        .onTrue(Commands.runOnce(() -> intake.outtakeFuel()))
        .onFalse(Commands.runOnce(() -> intake.stopWheels()));

    // Go to specified position
    driverController.povLeft()
        .onTrue(Commands.runOnce(() -> {
          // 3 meters and 25 degrees from the red hub on the left side
          drivetrain.setIdealPose(new Pose2d(14.63, 2.76, Rotation2d.fromDegrees(155)), true);
          useAutoDrive = true;
          useAutoTurn = true;
        }))
        .onFalse(Commands.runOnce(() -> {
          useAutoDrive = false;
          useAutoTurn = false;
        }));

    driverController.povDown()
        .onTrue(Commands.runOnce(() -> {
          // 3 meters striaght back from the hub
          drivetrain.setIdealPose(new Pose2d(14.91, 4.03, Rotation2d.fromDegrees(180)), true);
          useAutoDrive = true;
          useAutoTurn = true;
        }))
        .onFalse(Commands.runOnce(() -> {
          useAutoDrive = false;
          useAutoTurn = false;
        }));

    driverController.povRight()
        .onTrue(Commands.runOnce(() -> {
          // 3 meters and 25 degrees from the red hub on the right side
          drivetrain.setIdealPose(new Pose2d(14.63, 5.3, Rotation2d.fromDegrees(205)), true);
          useAutoDrive = true;
          useAutoTurn = true;
        }))
        .onFalse(Commands.runOnce(() -> {
          useAutoDrive = false;
          useAutoTurn = false;
        }));

    driverController.rightTrigger(triggerThreshold).onTrue(Commands.runOnce(() -> intake.armDown()));
    driverController.rightTrigger(triggerThreshold).onFalse(Commands.runOnce(() -> intake.armMid()));

    driverController.leftTrigger(triggerThreshold).onTrue(Commands.runOnce(() -> intake.armUp()));

    driverController.rightBumper().onTrue(Commands.runOnce(() -> intake.armFullUp()));

    /* --------------------------- Copilot Controller --------------------------- */

    copilotController.povUp().onTrue(Commands.runOnce(() -> shooter.setLaunchAngle(55)));
    copilotController.povLeft().onTrue(Commands.runOnce(() -> shooter.setLaunchAngle(58)));
    copilotController.povRight().onTrue(Commands.runOnce(() -> shooter.setLaunchAngle(62)));
    copilotController.povDown().onTrue(Commands.runOnce(() -> shooter.setLaunchAngle(65)));

    copilotController.x()
        .onTrue(Commands.runOnce(() -> shooter.outIndex()))
        .onFalse(Commands.runOnce(() -> shooter.stopIndex()));
    copilotController.y()
        .onTrue(Commands.runOnce(() -> shooter.inIndex()))
        .onFalse(Commands.runOnce(() -> shooter.stopIndex()));

    copilotController.a() // Shoot at a set speed
        .whileTrue(Commands.run(() -> shooter.shoot()))
        .onFalse(Commands.runOnce(() -> shooter.idleShoot()));

    copilotController.b() // Change hood angle and launch height based on distance from hub
        .whileTrue(Commands.run(() -> shooter.shoot(drivetrain.getPose())))
        .onFalse(Commands.runOnce(() -> shooter.idleShoot()));

    copilotController.rightBumper()
        .onTrue(Commands.runOnce(() -> intake.intakeFuel()))
        .onFalse(Commands.runOnce(() -> intake.stopWheels()));

    copilotController.leftBumper()
        .onTrue(Commands.runOnce(() -> intake.outtakeFuel()))
        .onFalse(Commands.runOnce(() -> intake.stopWheels()));

  }

  public void configureOutreachBindings() {
    CommandScheduler.getInstance().getActiveButtonLoop().clear();
    setOutreachtarget(outreachTarget);

    /* --------------------------- Driver Controller --------------------------- */

    driverController.y().onTrue(Commands.runOnce(() -> drivetrain.zeroHeading())); // button:Y - Reset field orientation

    driverController.a() // Shoot at a set speed
        .whileTrue(Commands.run(() -> shooter.shoot(manualLaunchSpeedPub.get())))
        .onFalse(Commands.runOnce(() -> shooter.stopLaunch()));

    // Point at the outreach target and auto shoot
    driverController.b()
        .onTrue(Commands.runOnce(() -> useAutoTurn = true))
        .whileTrue(Commands.run(() -> {
          drivetrain.setIdealRotation(Utils.directionToPose(drivetrain.getPose(), outreachTarget.toPose2d()));
          setShootValues(drivetrain.getPose(), outreachTarget.toPose2d());
          shooter.outreachShoot(launchAngle, launchVelocity);
        }))
        .onFalse(Commands.runOnce(() -> {
          useAutoTurn = false;
          shooter.stopLaunch();
        }));

    driverController.b().and(driverController.povLeft())
        .onTrue(Commands.runOnce(() -> {
          // set outreachTarget
          Pose2d targetHub2d = Utils.redToAllianceSpecific(new Pose2d(FieldConstants.RED_HUB, new Rotation2d()));
          Pose3d targetHub3d = new Pose3d(targetHub2d.getX(), targetHub2d.getY(), 1.5, new Rotation3d());
          setOutreachTarget(targetHub3d, 1.7);

          // set ideal pose for shooting without hitting the ceiling
          // [13.96745707840551, 2.8276569167798535, 151.52189908061618]
          drivetrain.setIdealPose(new Pose2d(14, 2.83, new Rotation2d()), true);
          useAutoDrive = true;
        }))
        .onFalse(Commands.runOnce(() -> {
          useAutoDrive = false;
        }));

    driverController.x().onTrue(Commands.runOnce(() -> {
      useCopilot = !useCopilot;
    }));

    driverController.start().onTrue(Commands.runOnce(() -> {
      useOutreachTargetEditing = !useOutreachTargetEditing;
    }));

    driverController.back().onTrue(Commands.runOnce(() -> setOutreachtarget(new Pose3d(drivetrain.getPose()))));

    driverController.povUp()
        .onTrue(Commands.runOnce(() -> shooter.inIndex()))
        .onFalse(Commands.runOnce(() -> shooter.stopIndex()));

    driverController.povDown()
        .onTrue(Commands.runOnce(() -> shooter.outIndex()))
        .onFalse(Commands.runOnce(() -> shooter.stopIndex()));

    // Right trigger pressed: down and intake in
    // Right trigger release: mid pos and stop intake
    driverController.rightTrigger(triggerThreshold).onTrue(Commands.runOnce(() -> {
      if (!useOutreachTargetEditing)
        intake.armDown();
    }));
    driverController.rightTrigger(triggerThreshold).onFalse(Commands.runOnce(() -> {
      if (!useOutreachTargetEditing)
        intake.armMid();
    }));

    // Left trigger: arm up
    driverController.leftTrigger(triggerThreshold).onTrue(Commands.runOnce(() -> {
      if (!useOutreachTargetEditing)
        intake.armUp();
    }));

    // Right bumper: arm all the way up
    driverController.rightBumper().onTrue(Commands.runOnce(() -> intake.armFullUp()));

    /* --------------------------- Copilot Controller --------------------------- */

  }

  /**
   * This section is used to calculate the speed multiplier and apply that as well
   * as a deadband to the controller's joysticks
   */
  private void getDriveValues() {
    leftStickX = MathUtil.applyDeadband(driverController.getLeftX(), JOYSTICK_AXIS_THRESHOLD);
    leftStickY = MathUtil.applyDeadband(driverController.getLeftY(), JOYSTICK_AXIS_THRESHOLD);
    rightStickX = MathUtil.applyDeadband(driverController.getRightX(), JOYSTICK_AXIS_THRESHOLD);

    if (useOutreachTargetEditing) {
      double rightStickY = MathUtil.applyDeadband(driverController.getRightY(), JOYSTICK_AXIS_THRESHOLD);
      double leftTrigger = MathUtil.applyDeadband(driverController.getLeftTriggerAxis(), triggerThreshold);
      double rightTrigger = MathUtil.applyDeadband(driverController.getRightTriggerAxis(), triggerThreshold);
      setOutreachTarget(
          -leftStickX * OutreachTargetingConstants.JOYSTICK_MULTIPLIER,
          leftStickY * OutreachTargetingConstants.JOYSTICK_MULTIPLIER,
          -rightStickY * OutreachTargetingConstants.JOYSTICK_MULTIPLIER,
          (rightTrigger - leftTrigger) * OutreachTargetingConstants.TRIGGER_MULTIPLIER);

      leftStickX = 0;
      leftStickY = 0;
      rightStickX = 0;
      return;
    }

    speedMult = 1;
    if (useCopilot) {
      if (Math.abs(leftStickX) > 0 || Math.abs(leftStickY) > 0 || Math.abs(rightStickX) > 0) {
        // Automatically take control when the driver moves the sticks
        speedMult *= driverController.leftBumper().getAsBoolean() ? 0.25 : 0.75;
      } else {
        // Allow the copilot controller to move the robot
        leftStickX = MathUtil.applyDeadband(copilotController.getLeftX(), JOYSTICK_AXIS_THRESHOLD);
        leftStickY = MathUtil.applyDeadband(copilotController.getLeftY(), JOYSTICK_AXIS_THRESHOLD);
        rightStickX = MathUtil.applyDeadband(copilotController.getRightX(), JOYSTICK_AXIS_THRESHOLD);

        speedMult *= 0.2;
      }
    } else {
      speedMult *= driverController.leftBumper().getAsBoolean() ? 0.25 : 1;
    }

    speedMultPub.set(speedMult);

    // Apply the speed multiplier
    leftStickX = leftStickX * speedMult;
    leftStickY = leftStickY * speedMult;
    rightStickX = rightStickX * speedMult;
  }

  public void setOutreachTarget(double xDelta, double yDelta, double zDelta, double heightDelta) {
    setOutreachTarget(new Pose3d(outreachTarget.getX() + xDelta, outreachTarget.getY() + yDelta,
        outreachTarget.getZ() + zDelta, new Rotation3d()), idealMaxHeight + heightDelta);
  }

  public void setOutreachtarget(Pose3d targetPose) {
    setOutreachTarget(targetPose, idealMaxHeight);
  }

  public void setOutreachTarget(Pose3d targetPose, double targetMaxHeight) {
    outreachTarget = targetPose;
    idealMaxHeight = targetMaxHeight;

    calculatedMaxHeight = Math.max(idealMaxHeight, targetPose.getZ());

    idealStraightLineHeight = 2
        * (calculatedMaxHeight + Math.sqrt(calculatedMaxHeight * (calculatedMaxHeight - outreachTarget.getZ())));
    idealStraightLineHeightSq = idealStraightLineHeight * idealStraightLineHeight;
    idealInverseTimeSquared = OutreachTargetingConstants.halfGravity
        / (idealStraightLineHeight - outreachTarget.getZ());

    outreachTargetPub.set(outreachTarget.toString());
    maxHeightPub.set(calculatedMaxHeight);

    field.getObject("Outreach Target").setPose(outreachTarget.toPose2d());
  }

  public void setShootValues(Pose2d botPose, Pose2d targetPose) {
    outreachTargetDistance = botPose.getTranslation().getDistance(targetPose.getTranslation());
    idealLaunchSlope = idealStraightLineHeight / outreachTargetDistance;
    if (idealLaunchSlope <= OutreachTargetingConstants.minSlope) {
      // Recalculate inverseTimeSquared and straightLineHeight
      straightLineHeight = outreachTargetDistance * OutreachTargetingConstants.minSlope;
      straightLineHeightSq = straightLineHeight * straightLineHeight;
      inverseTimeSquared = OutreachTargetingConstants.halfGravity / (straightLineHeight - outreachTarget.getZ());

      launchAngle = OutreachTargetingConstants.minAngle;
      launchVelocity = Math
          .sqrt(inverseTimeSquared * (outreachTargetDistance * outreachTargetDistance + straightLineHeightSq));
      minValuesPub.set(new double[] { outreachTargetDistance, idealLaunchSlope,
          straightLineHeight, straightLineHeightSq, inverseTimeSquared });
    } else if (idealLaunchSlope < OutreachTargetingConstants.maxSlope) {
      launchAngle = Math.toDegrees(Math.atan(idealLaunchSlope));
      // straightLineHeight is equivalent to the idealStraightLineHeight, so all the
      // ideal values work
      launchVelocity = Math.sqrt(
          idealInverseTimeSquared * (outreachTargetDistance * outreachTargetDistance + idealStraightLineHeightSq));
      midValuesPub.set(new double[] { outreachTargetDistance, idealLaunchSlope,
          idealStraightLineHeight, idealStraightLineHeightSq, idealInverseTimeSquared });
    } else {
      // Recalculate inverseTimeSquared and straightLineHeight
      straightLineHeight = outreachTargetDistance * OutreachTargetingConstants.maxSlope;
      straightLineHeightSq = straightLineHeight * straightLineHeight;
      inverseTimeSquared = OutreachTargetingConstants.halfGravity / (straightLineHeight - outreachTarget.getZ());

      launchAngle = OutreachTargetingConstants.maxAngle;
      launchVelocity = Math
          .sqrt(inverseTimeSquared * (outreachTargetDistance * outreachTargetDistance + straightLineHeightSq));
      maxValuesPub.set(new double[] { outreachTargetDistance, idealLaunchSlope,
          straightLineHeight, straightLineHeightSq, inverseTimeSquared });
    }
    outreachLaunchAnglePub.set(launchAngle);
    outreachLaunchSpeedPub.set(launchVelocity);
  }

  public void configureAutoCommands() {
    NamedCommands.registerCommand("stop", Commands.runOnce(() -> drivetrain.stop()));
    NamedCommands.registerCommand("moveHoodToLaunchPos", Commands.runOnce(() -> shooter.moveToLaunchPos()));
    NamedCommands.registerCommand("shoot", Commands.runOnce(() -> shooter.shoot()));
    NamedCommands.registerCommand("stopShoot", Commands.runOnce(() -> shooter.stopLaunch()));
    NamedCommands.registerCommand("autoShoot", Commands.runOnce(() -> shooter.shoot(drivetrain.getPose())));
    NamedCommands.registerCommand("inIndex", Commands.runOnce(() -> shooter.inIndex()));
    NamedCommands.registerCommand("outIndex", Commands.runOnce(() -> shooter.outIndex()));
    NamedCommands.registerCommand("stopIndex", Commands.runOnce(() -> shooter.stopIndex()));
    NamedCommands.registerCommand("inIntake", Commands.runOnce(() -> intake.intakeFuel()));
    NamedCommands.registerCommand("outIntake", Commands.runOnce(() -> intake.outtakeFuel()));
    NamedCommands.registerCommand("stopIntake", Commands.runOnce(() -> intake.stopWheels()));
    NamedCommands.registerCommand("armFullUp", Commands.runOnce(() -> intake.armFullUp()));
    NamedCommands.registerCommand("armUp", Commands.runOnce(() -> intake.armUp()));
    NamedCommands.registerCommand("armMid", Commands.runOnce(() -> intake.armMid()));
    NamedCommands.registerCommand("armDown", Commands.runOnce(() -> intake.armDown()));
  }

  private void configureAutoChooser() {
    autoChooser.setDefaultOption("Nothing", -1);
    for (int i = 0; i < AutoConstants.AutoPaths.length; ++i) {
      autoChooser.addOption(AutoConstants.AutoPaths[i], i);
    }

    SmartDashboard.putData("Auto Choices", autoChooser);
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    if (autoChooser.getSelected() == -1) {
      return Commands.none();
    }
    return new PathPlannerAuto(AutoConstants.AutoPaths[autoChooser.getSelected()]);
  }
}

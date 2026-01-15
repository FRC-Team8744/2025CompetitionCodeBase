// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.Constants.ConstantsOffboard;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.commands.CoralEject;
import frc.robot.commands.ElevatorToIntakeAlgae;
import frc.robot.commands.ElevatorToScore;
import frc.robot.commands.NoTwoPieces;
import frc.robot.commands.ResetEncoders;
import frc.robot.commands.TeleopScore;
import frc.robot.subsystems.ColorInterface;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.LEDS;
import frc.robot.subsystems.ScoringMechSensor;
import frc.robot.subsystems.alignment.AlignToPole;
import frc.robot.subsystems.alignment.AlignToPoleX;
import frc.robot.subsystems.alignment.StrafeOnTarget;
import frc.robot.subsystems.drive.RunSlow;
import frc.robot.subsystems.drive.SpeedProcessor;
import frc.robot.subsystems.drive.Teleop;
import frc.robot.subsystems.mechanisms.AlgaeMechanism;
// import frc.robot.subsystems.mechanisms.AlgaeMechanism;
import frc.robot.subsystems.mechanisms.Climber;
import frc.robot.subsystems.mechanisms.CoralScoring;
import frc.robot.subsystems.mechanisms.Elevator;
import frc.robot.subsystems.mechanisms.Intake;
import frc.robot.subsystems.mechanisms.IntakePivot;
import frc.robot.subsystems.mechanisms.ScoringMechanismPivot;
import frc.robot.subsystems.vision.PhotonVisionGS;
import frc.robot.subsystems.vision.PhotonVisionGS2;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.commands.RunIntake;
import frc.robot.commands.RunIntakeAutoSource;


/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems
  private final Elevator m_elevator;
  private final Intake m_intake;
  private final IntakePivot m_intakePivot;
  private final ScoringMechanismPivot m_scoringMechPivot;
  private final CoralScoring m_coral;
  private final Climber m_climber;
  private final LEDS m_leds;
  private final AlgaeMechanism m_algae;
  private final ScoringMechSensor m_scoringMechSensor;
  private final AlignToPoleX m_alignToPoleX;
  private final AlignToPole m_alignToPoleY;
  private final StrafeOnTarget m_strafeOnTarget;
  private final Teleop m_teleop;
  private final RunSlow m_runSlow;
  private final SpeedProcessor m_speedProcessor;
  private final DriveSubsystem m_robotDrive;
  // The driver's controller
  private final CommandXboxController m_driver;
  private final CommandXboxController m_coDriver;
  private final AutoCommandManager m_autoManager;
  
  
  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    PhotonVisionGS m_vision = new PhotonVisionGS();
    PhotonVisionGS2 m_vision2 = new PhotonVisionGS2();
    m_elevator = new Elevator();
    m_intake = new Intake();
    m_intakePivot = new IntakePivot();
    m_scoringMechPivot = new ScoringMechanismPivot();
    m_coral = new CoralScoring();
    m_climber = new Climber();
    m_leds = new LEDS();
    m_algae = new AlgaeMechanism(m_leds);
    m_scoringMechSensor = new ScoringMechSensor();
    m_alignToPoleX = new AlignToPoleX();
    m_alignToPoleY = new AlignToPole();
    m_strafeOnTarget = new StrafeOnTarget();
    // The driver's controller
    m_driver = new CommandXboxController(OIConstants.kDriverControllerPort);
    m_coDriver = new CommandXboxController(1);
    m_teleop = new Teleop(OIConstants.kDeadband, 
    
      // The left stick controls translation of the robot.
      // Turning is controlled by the X axis of the right stick.
      () -> -m_driver.getLeftX() * SwerveConstants.kMaxSpeedTeleop,
      () -> -m_driver.getLeftY() * SwerveConstants.kMaxSpeedTeleop,  
      () -> -m_driver.getRightX() * ConstantsOffboard.MAX_ANGULAR_RADIANS_PER_SECOND);
    m_runSlow = new RunSlow();
    m_speedProcessor = new SpeedProcessor(m_teleop, m_alignToPoleX, m_alignToPoleY, m_strafeOnTarget, m_runSlow);
    m_robotDrive = new DriveSubsystem(m_vision, m_vision2, m_leds, m_speedProcessor);
    m_autoManager = new AutoCommandManager(m_leds, m_elevator, m_intake, m_algae, m_climber, m_coral, m_intakePivot, m_scoringMechPivot, m_vision, m_vision2, m_alignToPoleY, m_alignToPoleX, null, m_robotDrive, null,m_scoringMechSensor);
    
    m_leds.ledOn(0,0,255);
    
    // Configure the button bindings
    configureButtonBindings();

  // Configure default commands
      m_robotDrive.setDefaultCommand(new RunCommand(() -> m_robotDrive.drive(), m_robotDrive));
    // m_autoChooser = AutoBuilder.buildAutoChooser();  // Default auto will be 'Commands.none()'

    // SmartDashboard.putData("Auto Mode", m_autoChooser);
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link edu.wpi.first.wpilibj.GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then calling passing it to a
   * {@link JoystickButton}.
   */
  
  private void configureButtonBindings() {
    m_driver.back().onTrue(Commands.runOnce (() -> m_robotDrive.zeroGyro()));
    m_driver.rightStick()
    .toggleOnTrue(Commands.runOnce(() -> Constants.isAutoRotate = Constants.isAutoRotate == RotationEnum.STRAFEONTARGET ? RotationEnum.NONE : RotationEnum.STRAFEONTARGET));
    
    m_driver.rightTrigger()
    // .whileTrue(new RunElevator(m_elevator).alongWith(Commands.runOnce(() -> m_robotDrive.isAutoYSpeed = true)).alongWith(Commands.runOnce(() -> m_robotDrive.Constants.isAutoXSpeed = true)).alongWith(Commands.runOnce(() -> m_scoringMechPivot.rotatePivot(m_scoringMechPivot.scoringMechGoalAngle)).onlyWhile((() -> m_elevator.getMotorPosition() >= ((327 * m_elevator.percentOfElevator) * .75)))))
    // .whileFalse(Commands.runOnce(() -> m_scoringMechPivot.rotatePivot(0)).alongWith(Commands.runOnce(() -> m_elevator.rotate(0)).onlyWhile((() -> m_scoringMechPivot.getPositionAngle() >= -20))));
    .whileTrue(new ElevatorToScore(m_elevator, m_robotDrive, m_scoringMechPivot, m_algae, m_alignToPoleX));

    m_driver.leftTrigger()
    .whileTrue(new SequentialCommandGroup(Commands.runOnce(() -> Constants.stopNoTwoPieces = true), new RunIntake(m_leds, m_intake, m_intakePivot, m_coral, m_scoringMechSensor, m_algae, new ElevatorToIntakeAlgae(m_elevator, m_robotDrive, m_scoringMechPivot, m_algae), new NoTwoPieces(m_intake, m_intakePivot))) );
 
    m_driver.y()
    .whileTrue(new TeleopScore(m_coral, m_elevator, m_intake, m_intakePivot, m_scoringMechSensor, m_algae, m_scoringMechPivot, m_robotDrive).andThen(Commands.waitUntil((() -> Constants.hasReachedX))).finallyDo((() -> {Constants.isAutoYSpeed = false; Constants.isAutoXSpeed = false; Constants.isAutoRotate = RotationEnum.NONE;})));

    m_driver.x()
    .whileTrue(new CoralEject(m_intake, m_coral));

    m_driver.a()
    .whileTrue(Commands.runOnce(() -> m_intakePivot.intakeDown(-350)).alongWith(Commands.runOnce(() -> m_intake.stopBoth())));

    m_driver.leftBumper()
    .whileTrue(Commands.runOnce(() -> m_intake.runIntake(0.3)))
    .whileFalse(Commands.runOnce(() -> m_intake.stopBoth()));

    m_driver.pov(90)
    .whileTrue(new RunIntakeAutoSource(m_intake, m_intakePivot, m_coral, m_scoringMechSensor, m_algae, null, null));

    m_driver.start()
    .whileTrue(new ResetEncoders(m_elevator, m_scoringMechPivot, m_intakePivot));

    m_driver.pov(0)
    .whileTrue(Commands.runOnce(() -> Constants.visionElevator = !Constants.visionElevator));

    m_driver.pov(180)
    .whileTrue(Commands.runOnce(() -> Constants.sensorMode = !Constants.sensorMode));

    m_driver.pov(270)
    .whileTrue(Commands.runOnce(() -> Constants.newAlgae = !Constants.newAlgae));

    m_driver.rightBumper()
    .whileTrue(Commands.runOnce(() -> Constants.stopNoTwoPieces = true))
    .whileFalse(Commands.runOnce(() -> Constants.stopNoTwoPieces = false));
    
    m_coDriver.rightBumper()
    .toggleOnTrue(Commands.runOnce(() -> Constants.leftPole = false));

    m_coDriver.rightTrigger()
    .toggleOnTrue(Commands.runOnce(() -> Constants.leftPole = false));
    
    m_coDriver.leftBumper()
    .toggleOnTrue(Commands.runOnce(() -> Constants.leftPole = true));

    m_coDriver.leftTrigger()
    .toggleOnTrue(Commands.runOnce(() -> Constants.leftPole = true));

    // m_coDriver.rightTrigger()
    // .toggleOnTrue(Commands.runOnce(() -> Constants.scoringMode = "Coral")
    // .alongWith(Commands.runOnce(() -> m_leds.SetSegmentByIntakeMech(Color.kWhite, 50))));

    // m_coDriver.leftTrigger()
    // .toggleOnTrue(Commands.runOnce(() -> Constants.scoringMode = "Algae")
    // .alongWith(Commands.runOnce(() -> m_leds.SetSegmentByIntakeMech(ColorInterface.Algae, 50))));

    m_driver.b()
    .whileTrue(Commands.runOnce(() -> Constants.isAutoYSpeed = false).alongWith(Commands.runOnce(() -> Constants.isAutoXSpeed = false).alongWith(Commands.runOnce(() -> Constants.isAutoRotate = RotationEnum.NONE))));

    // m_coDriver.a()
    // .whileTrue(new TimerTest());

    m_coDriver.pov(0)
    .whileTrue(Commands.runOnce(() -> m_elevator.setScoringPreset(.9, -136, "L4", .49, -260, "Net"))
    .alongWith(Commands.runOnce(() -> Constants.scoringMode = "Coral")
    .alongWith(Commands.runOnce(() -> m_leds.SetSegmentByLevel(1.0, ColorInterface.L1, 50)))));
    m_coDriver.pov(90)
    .whileTrue(Commands.runOnce(() -> m_elevator.setScoringPreset(.53, 0, "L3", .49, -260, "L3"))
    .alongWith(Commands.runOnce(() -> Constants.scoringMode = "Coral")
    .alongWith(Commands.runOnce(() -> m_leds.SetSegmentByLevel(.75, ColorInterface.L1, 50)))));
    m_coDriver.pov(180)
    .whileTrue(Commands.runOnce(() -> m_elevator.setScoringPreset(.20, 0, "L1", .30, -260, "Processor"))
    .alongWith(Commands.runOnce(() -> Constants.scoringMode = "Coral")
    .alongWith(Commands.runOnce(() -> m_leds.SetSegmentByLevel(.25, ColorInterface.L1, 50)))));
    m_coDriver.pov(270)
    .whileTrue(Commands.runOnce(() -> m_elevator.setScoringPreset(.34, 0, "L2", .30, -260, "L2"))
    .alongWith(Commands.runOnce(() -> Constants.scoringMode = "Coral")
    .alongWith(Commands.runOnce(() -> m_leds.SetSegmentByLevel(.5, ColorInterface.L1, 50)))));
    m_coDriver.b()
    .whileTrue(Commands.runOnce(() -> Constants.scoringMode = "Algae")
    .alongWith(Commands.runOnce(() -> m_elevator.setScoringPreset(0.49, -260, "L1", 0.49, -260, "L3"))));
    m_coDriver.x()
    .whileTrue(Commands.runOnce(() -> Constants.scoringMode = "Algae")
    .alongWith(Commands.runOnce(() -> m_elevator.setScoringPreset(0.3, -260, "L1", 0.3, -260, "L2"))));

    m_coDriver.back()
    .whileTrue(Commands.runOnce(() -> m_elevator.setScoringPreset(.99, -200, "100%", .99, -200, "100%")));
  }

  public Command getAutonomousCommand() {
    Command autoCommand = m_autoManager.getAutoManagerSelected();
    return autoCommand;
  }
}
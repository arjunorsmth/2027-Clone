// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static frc.robot.subsystems.SuperStructure.WantedState.*;

import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.FieldConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.configs.RobotConfiguration;
import frc.robot.configs.RobotIdentity;
import frc.robot.generated.TunerConstants;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.SuperStructure;
import frc.robot.subsystems.base.MotorIOTalonFX;
import frc.robot.subsystems.base.SimMotorIOTalonFX;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.elevator.ElevatorSubsystem;
// import frc.robot.subsystems.end_effector.EndEffectorRollerSubsystem;
// import frc.robot.subsystems.end_effector.EndEffectorWristSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.util.ConditionalCallbackManager;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final ConditionalCallbackManager callbackManager;

  private final Drive drive;
  private final Vision vision;
  private final ElevatorSubsystem elevator;
  // private final EndEffectorRollerSubsystem endEffectorRoller;
  // private final EndEffectorWristSubsystem endEffectorWrist;

  private final RobotConfiguration configuration;
  // private final SimulatedRobotState simulatedRobotState;

  private final SuperStructure superStructure;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  private final Command firstAuto;

  private final FollowPath.Builder runTimeBuilder;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer(ConditionalCallbackManager callbackManager) {

    this.callbackManager = callbackManager;
    configuration = RobotConfiguration.getRobotConfiguration(RobotIdentity.get());

    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

        vision =
          new Vision(
            drive::addVisionMeasurement, 
            new VisionIOLimelight(VisionConstants.camera0Name, drive::getRotation),
            new VisionIOLimelight(VisionConstants.camera1Name, drive::getRotation),
            new VisionIOLimelight(VisionConstants.camera2Name, drive::getRotation),
            new VisionIOLimelight(VisionConstants.camera3Name, drive::getRotation));

        // The ModuleIOTalonFXS implementation provides an example implementation for
        // TalonFXS controller connected to a CANdi with a PWM encoder. The
        // implementations
        // of ModuleIOTalonFX, ModuleIOTalonFXS, and ModuleIOSpark (from the Spark
        // swerve
        // template) can be freely intermixed to support alternative hardware
        // arrangements.
        // Please see the AdvantageKit template documentation for more information:
        // https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations
        //
        // drive =
        // new Drive(
        // new GyroIOPigeon2(),
        // new ModuleIOTalonFXS(TunerConstants.FrontLeft),
        // new ModuleIOTalonFXS(TunerConstants.FrontRight),
        // new ModuleIOTalonFXS(TunerConstants.BackLeft),
        // new ModuleIOTalonFXS(TunerConstants.BackRight));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));

        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});

        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        break;
    }

    runTimeBuilder = new FollowPath.Builder(
      drive, 
      drive::getPose, 
      drive::getChassisSpeeds, 
      drive::runVelocity, 
      new PIDController(2, 0, 0), 
      new PIDController(1, 0, 0), 
      new PIDController(0.2, 0, 0));

    FollowPath.Builder autoPathBuilder = new FollowPath.Builder(
      drive,
      drive::getPose,
      drive::getChassisSpeeds,
      drive::runVelocity,
      new PIDController(2.0, 0.0, 0.0),
      new PIDController(1.0, 0.0, 0.0),
      new PIDController(0.2, 0.0, 0.0)
        ).withDefaultShouldFlip()
        .withTRatioBasedTranslationHandoffs(true);

    Path firstStraight = new Path("first-straight");

    firstAuto = autoPathBuilder
      .withPoseReset(drive::setPose)
      .build(firstStraight);

    autoPathBuilder.withPoseReset(ignored -> {});

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "BLine-first-straight", firstAuto);

    elevator = buildElevatorSubsystem();
    // endEffectorRoller = buildEndEffectorRollerSubsystem();
    // endEffectorWrist = buildEndEffectorWristSubsystem();

    superStructure = new SuperStructure(this);

    // Configure the button bindings
    configureButtonBindings();
  }

  public Drive getDriveSubsystem() {
    return drive;
  }
  

  public SuperStructure getSuperStructure() {
    return superStructure;
  }

  public ElevatorSubsystem getElevatorSubsystem() {
    return elevator;
  }

  /* public EndEffectorRollerSubsystem getEndEffectorRollerSubsystem() {
    return endEffectorRoller;
  }

  public EndEffectorWristSubsystem getEndEffectorWristSubsystem() {
    return endEffectorWrist;
  }
  */
  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then passing it to a {@link
   * org.wpilib.command2.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Lock to 0° when A button is held
    /* controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.ZERO));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive)); */

    // Reset gyro to 0° when B button is pressed
    controller
        .leftBumper()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));

    controller
        .a()
        .onTrue(Commands.runOnce(() -> superStructure.setWantedStateCommand(L1_SCORE)))
        .onFalse(Commands.runOnce(() -> superStructure.setWantedStateCommand(DEFAULT_STATE)));

    controller
        .b()
        .onTrue(Commands.runOnce(() -> superStructure.setWantedStateCommand(L2_SCORE)))
        .onFalse(Commands.runOnce(() -> superStructure.setWantedStateCommand(DEFAULT_STATE)));

    controller
        .x()
        .onTrue(Commands.runOnce(() -> superStructure.setWantedStateCommand(L3_SCORE)))
        .onFalse(Commands.runOnce(() -> superStructure.setWantedStateCommand(DEFAULT_STATE)));

    controller
        .y()
        .onTrue(Commands.runOnce(() -> superStructure.setWantedStateCommand(L4_SCORE)))
        .onFalse(Commands.runOnce(() -> superStructure.setWantedStateCommand(DEFAULT_STATE)));
    
    controller
        .povDown()
        .whileTrue(Commands.runOnce(() -> superStructure.setWantedStateCommand(HOME)))
        .onFalse(Commands.runOnce(() -> superStructure.setWantedStateCommand(DEFAULT_STATE)));

    controller
        .a()
        .whileTrue(Commands.deferredProxy(() -> runTimeBuilder.build(new Path(new Path.Waypoint(FieldConstants.exampleScoringPose)))));

    controller.povLeft().whileTrue(
        Commands.run(elevator::updateTuning));

    //end effector commands need to go in (in place of getAutonomousCommand)
    /* controller
        .rightTrigger()
        .and(superStructure.scoringTrigger())
        .onTrue(Commands.runOnce(() ->endEffectorRoller.setWantedState(EndEffectorRollerSubsystem.WantedState.SCORE)))
        .onFalse(Commands.runOnce(() ->endEffectorRoller.setWantedState(EndEffectorRollerSubsystem.WantedState.IDLE)));
    */
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  private ElevatorSubsystem buildElevatorSubsystem() {
    if (RobotBase.isSimulation()) {
      return new ElevatorSubsystem(
          callbackManager,
          new SimMotorIOTalonFX(
              configuration.getElevatorConfiguration().getLeaderConfig(), callbackManager));
    } else {
      return new ElevatorSubsystem(
          callbackManager,
          new MotorIOTalonFX(
              configuration.getElevatorConfiguration().getLeaderConfig(), callbackManager));
    }
  }

  /* private EndEffectorRollerSubsystem buildEndEffectorRollerSubsystem() {
    if (RobotBase.isSimulation()) {
      return new EndEffectorRollerSubsystem(
          callbackManager,
          new SimMotorIOTalonFX(
              configuration.getEndEffectorRollerConfig().getRollerConfig(), callbackManager));
    } else {
      return new EndEffectorRollerSubsystem(
          callbackManager,
          new MotorIOTalonFX(
              configuration.getEndEffectorRollerConfig().getRollerConfig(), callbackManager));
    }
  }

  private EndEffectorWristSubsystem buildEndEffectorWristSubsystem() {
    if (RobotBase.isSimulation()) {
      return new EndEffectorWristSubsystem(
          callbackManager,
          new SimMotorIOTalonFX(
              configuration.getEndEffectorWristConfig().getServoConfig(), callbackManager));
    } else {
      return new EndEffectorWristSubsystem(
          callbackManager,
          new MotorIOTalonFX(
              configuration.getEndEffectorWristConfig().getServoConfig(), callbackManager));
    }
  }
  */
}

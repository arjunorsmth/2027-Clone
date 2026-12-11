package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.ElevatorSubsystem;
import frc.robot.subsystems.end_effector.EndEffectorRollerSubsystem;
import frc.robot.subsystems.end_effector.EndEffectorWristSubsystem;

import java.util.function.BooleanSupplier;

import org.littletonrobotics.junction.Logger;

@SuppressWarnings("unused")
public class SuperStructure extends SubsystemBase {
  private final RobotContainer container;
  private final RobotState robotState;
  private final Drive drive;
  private final ElevatorSubsystem elevator;
  private final EndEffectorWristSubsystem endEffectorWrist;
  private final EndEffectorRollerSubsystem endEffectorRoller;

  private boolean updateFromVisionEnabled = true;

  private Pose2d currentRobotPose = new Pose2d();
  private ChassisSpeeds currentChassisSpeeds = new ChassisSpeeds();
  private double chassisVelocityMagnitude = 0.0;
  private boolean visionObservationLatch;

  public enum WantedState {
    STOPPED,
    DEFAULT_STATE,
    HOME,
    L1_SCORE,
    L2_SCORE,
    L3_SCORE,
    L4_SCORE,
    BARGE_SCORE,

    SYS_ID
  }

  private enum CurrentState {
    STOPPED,
    DEFAULT_STATE,
    HOMING,
    L1_SCORING,
    L2_SCORING,
    L3_SCORING,
    L4_SCORING,
    BARGE_SCORING,

    SYS_ID
  }

  private WantedState wantedState = WantedState.DEFAULT_STATE;
  private CurrentState currentState = CurrentState.DEFAULT_STATE;
  private ElevatorSubsystem.WantedState elevatorWantedState = ElevatorSubsystem.WantedState.IDLE;
  private EndEffectorWristSubsystem.WantedState endEffectorWristWantedState = EndEffectorWristSubsystem.WantedState.IDLE;

  public SuperStructure(RobotContainer container) {
    this.container = container;
    this.drive = container.getDriveSubsystem();
    this.robotState = container.getRobotState();
    this.elevator = container.getElevatorSubsystem();
    this.endEffectorRoller = container.getEndEffectorRollerSubsystem();
    this.endEffectorWrist = container.getEndEffectorWristSubsystem();
  }

  @Override
  public void periodic() {
    currentRobotPose = robotState.getFieldToRobotPose();
    // boolean isBlueAlliance = FieldConstants.isBlueAlliance();
    currentChassisSpeeds = robotState.getMeasuredFieldRelativeSpeeds();
    chassisVelocityMagnitude =
        Math.hypot(currentChassisSpeeds.vxMetersPerSecond, currentChassisSpeeds.vyMetersPerSecond);

    currentState = handleStateTransitions();

    Logger.recordOutput("SuperStructure/CurrentState", currentState);
    Logger.recordOutput("SuperStructure/WantedState", wantedState);
    Logger.recordOutput("SuperStructure/ElevatorWantedState", elevatorWantedState);
    Logger.recordOutput("SuperStructure/EndEffectorWristWantedState", endEffectorWristWantedState);
    Logger.recordOutput("SuperStructure/RobotPose", currentRobotPose);

    applyStates();
  }

  private CurrentState handleStateTransitions() {
    return switch (wantedState) {
      case STOPPED -> CurrentState.STOPPED;
      case DEFAULT_STATE -> CurrentState.DEFAULT_STATE;
      case HOME -> CurrentState.HOMING;
      case L1_SCORE -> CurrentState.L1_SCORING;
      case L2_SCORE -> CurrentState.L2_SCORING;
      case L3_SCORE -> CurrentState.L3_SCORING;
      case L4_SCORE -> CurrentState.L4_SCORING;
      case BARGE_SCORE -> CurrentState.BARGE_SCORING;

      case SYS_ID -> CurrentState.SYS_ID;
    };
  }

  private void applyStates() {
    switch (currentState) {
      case STOPPED -> stopped();
      case DEFAULT_STATE -> defaultState();
      case HOMING -> homing();
      case L1_SCORING -> l1Scoring();
      case L2_SCORING -> l2Scoring();
      case L3_SCORING -> l3Scoring();
      case L4_SCORING -> l4Scoring();
      case BARGE_SCORING -> bargeScoring();
      case SYS_ID -> {}
    }
  }

  public BooleanSupplier isReadyToScore() {
    return () -> 
        elevator.atSetpoint() 
        && endEffectorWrist.atSetpoint()
        && switch (currentState) {
          case L1_SCORING, L2_SCORING, L3_SCORING, L4_SCORING, BARGE_SCORING -> true;
          default -> false;
        };
  }

  public Trigger scoringTrigger() {
    return new Trigger(isReadyToScore());
  }

  private void stopped() {
    elevator.setWantedState(ElevatorSubsystem.WantedState.IDLE);
    endEffectorWrist.setWantedState(EndEffectorWristSubsystem.WantedState.IDLE);
  }

  private void defaultState() {
    elevator.setWantedState(elevatorWantedState);
    endEffectorWrist.setWantedState(endEffectorWristWantedState);
  }

  private void homing() {
    if (edu.wpi.first.wpilibj.RobotState.isEnabled()) {
      elevator.setWantedState(ElevatorSubsystem.WantedState.HOME);
    } else {
      elevator.manualHome();
    }
  }

  public boolean isHomed() {
    return elevator.isHomed();
  }

  public void l1Scoring() {
    elevator.setWantedState(ElevatorSubsystem.WantedState.MOVE_TO_POSITION, Constants.ElevatorConstants.ELEVATOR_L1);
    endEffectorWrist.setWantedState(EndEffectorWristSubsystem.WantedState.MOVE_TO_POSITION, Constants.EndEffectorWristConstants.END_EFFECTOR_P1);
  }

  public void l2Scoring() {
    elevator.setWantedState(ElevatorSubsystem.WantedState.MOVE_TO_POSITION, Constants.ElevatorConstants.ELEVATOR_L2);
    endEffectorWrist.setWantedState(EndEffectorWristSubsystem.WantedState.MOVE_TO_POSITION, Constants.EndEffectorWristConstants.END_EFFECTOR_P2);
  }

  public void l3Scoring() {
    elevator.setWantedState(ElevatorSubsystem.WantedState.MOVE_TO_POSITION, Constants.ElevatorConstants.ELEVATOR_L3);
    endEffectorWrist.setWantedState(EndEffectorWristSubsystem.WantedState.MOVE_TO_POSITION, Constants.EndEffectorWristConstants.END_EFFECTOR_P3);
  }

  public void l4Scoring() {
    elevator.setWantedState(ElevatorSubsystem.WantedState.MOVE_TO_POSITION, Constants.ElevatorConstants.ELEVATOR_L4);
    endEffectorWrist.setWantedState(EndEffectorWristSubsystem.WantedState.MOVE_TO_POSITION, Constants.EndEffectorWristConstants.END_EFFECTOR_P4);
  }

  public void bargeScoring() {
    elevator.setWantedState(ElevatorSubsystem.WantedState.MOVE_TO_POSITION, Constants.ElevatorConstants.ELEVATOR_BARGE);
    endEffectorWrist.setWantedState(EndEffectorWristSubsystem.WantedState.MOVE_TO_POSITION, Constants.EndEffectorWristConstants.END_EFFECTOR_P5);
  }

  public void setWantedStateCommand(WantedState superState) {
    this.wantedState = superState;
  }
}

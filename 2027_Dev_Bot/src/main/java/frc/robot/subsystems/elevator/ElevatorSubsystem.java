package frc.robot.subsystems.elevator;

import frc.robot.Constants;
import frc.robot.subsystems.base.MotorIO;
import frc.robot.subsystems.base.servo.ServoWithFollowersSubsystem;
import frc.robot.util.ConditionalCallbackManager;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;

public class ElevatorSubsystem extends ServoWithFollowersSubsystem {
  private boolean isHomed = false;
  private static final double zero = Constants.ElevatorConstants.ELEVATOR_ZERO;
  private double wantedPosition = Constants.ElevatorConstants.ELEVATOR_ZERO;
  private static final double homingDutyCycle = -0.1;
  private static final double homingVelocityThreshold = 0.1;
  private static final double homingSettleTime = 0.1;
  private static final double homingZero = Constants.ElevatorConstants.ELEVATOR_ZERO;

  private final String logKeyWantedState;
  private final String getLogKeySystemState;
  private final String logKeyMeasuredPosition;
  private final String logKeyMeasuredVelocity;
  private final String logKeySetpoint;
  private final String logKeyAtSetpoint;
  private final String logKeyPositionError;

  public ElevatorSubsystem(
      ConditionalCallbackManager callbackManager, MotorIO leaderIO) {
    super(callbackManager, leaderIO);

    this.logKeyWantedState = "Subsystem/Elevator/WantedState";
    this.getLogKeySystemState = "Subsystem/Elevator/SystemState";
    this.logKeyMeasuredPosition = "Subsystem/Elevator/MeasuredPosition";
    this.logKeyMeasuredVelocity = "Subsystem/Elevator/MeasuredVelocity";
    this.logKeySetpoint = "Subsystem/Elevator/Setpoint";
    this.logKeyAtSetpoint = "Subsystem/Elevator/AtSetpoint";
    this.logKeyPositionError = "Subsystem/Elevator/PositionError";
  }

  public enum WantedState {
    HOME,
    IDLE,
    MOVE_TO_POSITION
  }

  public enum SystemState {
    HOMING,
    IDLING,
    MOVING_TO_POSITION
  }

  private SystemState systemState = SystemState.HOMING;
  private WantedState wantedState = WantedState.HOME;

  @Override
  public void periodic() {
    super.periodic();
    systemState = handleStateTransition();
    Logger.recordOutput(logKeyWantedState, wantedState);
    Logger.recordOutput(getLogKeySystemState, systemState);
    Logger.recordOutput(logKeyMeasuredPosition, getCurrentMechanismRawPosition());
    Logger.recordOutput(logKeyMeasuredVelocity, getCurrentMechanismVelocity());
    Logger.recordOutput(logKeySetpoint, getMechanismPositionSetpoint());
    Logger.recordOutput(logKeyAtSetpoint, atSetpoint());
    Logger.recordOutput(logKeyPositionError, getMechanismPositionSetpoint() - getCurrentMechanismRawPosition());
    applyState();
  }

  public boolean isHomed() {
    return isHomed;
  }

  public SystemState handleStateTransition() {
    if (!isHomed) {
      return SystemState.HOMING;
    }

    return switch (wantedState) {
      case HOME -> SystemState.HOMING;
      case IDLE -> SystemState.IDLING;
      case MOVE_TO_POSITION -> SystemState.MOVING_TO_POSITION;
    };
  }

  public void applyState() {
    switch (systemState) {
      case IDLING -> {
        setMotionMagicSetpoint(zero);
      }
      case MOVING_TO_POSITION -> {
        setMotionMagicSetpoint(wantedPosition);
      }
      case HOMING -> {
        isHomed = home(homingDutyCycle, homingVelocityThreshold, homingSettleTime, homingZero);

        if (isHomed) {
          systemState = SystemState.IDLING;
          if (wantedState == WantedState.HOME) {
            setWantedState(WantedState.IDLE);
          }
        }
      }
    }
  }

  public void setWantedState(WantedState wantedState) {
    if (wantedState == WantedState.HOME && this.wantedState != WantedState.HOME) {
      isHomed = false;
    }
    this.wantedState = wantedState;
  }

  public void setWantedState(WantedState wantedState, double wantedPosition) {
    if (wantedState == WantedState.HOME && this.wantedState != WantedState.HOME) {
      isHomed = false;
    }
    this.wantedState = wantedState;
    this.wantedPosition = wantedPosition;
  }

  public boolean atSetpoint() {
    if (!isHomed || systemState != SystemState.MOVING_TO_POSITION) {
        return false;
    }

    else {
      return MathUtil
          .isNear(getCurrentMechanismRawPosition(), wantedPosition, Constants.ElevatorConstants.ELEVATOR_POSITION_TOLERANCE) &&
      MathUtil
          .isNear(getCurrentMechanismVelocity(), 0, Constants.ElevatorConstants.ELEVATOR_VELOCITY_TOLERANCE);
    }
  }

  public void manualHome() {
    setEncoderPositionInMechanismUnits(0.0);
    isHomed = true;
  }
}

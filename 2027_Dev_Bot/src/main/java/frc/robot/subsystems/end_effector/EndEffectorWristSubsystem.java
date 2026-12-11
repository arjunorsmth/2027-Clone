package frc.robot.subsystems.end_effector;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.base.MotorIO;
import frc.robot.subsystems.base.servo.ServoMotorSubsystem;
import frc.robot.util.ConditionalCallbackManager;

public class EndEffectorWristSubsystem extends ServoMotorSubsystem {
    private boolean isHomed = false;
    private static final double zero = Constants.EndEffectorWristConstants.END_EFFECTOR_ZERO;
    private double wantedPosition = Constants.EndEffectorWristConstants.END_EFFECTOR_ZERO;
    private final String logKeyWantedState;
    private final String getLogKeySystemState; 

    public EndEffectorWristSubsystem(
        RobotState robotState, ConditionalCallbackManager callbackManager, MotorIO pivotMotorIO) {
      super(robotState, callbackManager, pivotMotorIO); 
      this.logKeyWantedState = "Subsystem/EndEffectorWrist/WantedState";
      this.getLogKeySystemState = "Subsystem/EndEffectorWrist/SystemState";
    }   

    public enum WantedState {
      IDLE,
      MOVE_TO_POSITION
    } 

    public enum SystemState {
      IDLING,
      MOVING_TO_POSITION
    }   

    private SystemState systemState = SystemState.IDLING;
    private WantedState wantedState = WantedState.IDLE; 

    @Override
    public void periodic() {
      super.periodic();
      systemState = handleStateTransition();
      Logger.recordOutput(logKeyWantedState, wantedState);
      Logger.recordOutput(getLogKeySystemState, systemState);
      applyState();
    }   

    public boolean isHomed() {
      return isHomed;
    }   

    public SystemState handleStateTransition() {
      if (!isHomed) {
        return SystemState.IDLING;
      } 
      return switch (wantedState) {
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
      }
    }   

    public void setWantedState(WantedState wantedState) {
      this.wantedState = wantedState;
    }   

    public void setWantedState(WantedState wantedState, double wantedPosition) {
      this.wantedState = wantedState;
      this.wantedPosition = wantedPosition;
    }   

    public boolean atSetpoint() {
      if (!isHomed || systemState != SystemState.MOVING_TO_POSITION) {
          return false;
      } 
      else {
        return MathUtil
            .isNear(getCurrentMechanismRawPosition(), wantedPosition, Constants.EndEffectorWristConstants.END_EFFECTOR_POSITION_TOLERANCE) &&
        MathUtil
            .isNear(getCurrentMechanismVelocity(), 0, Constants.EndEffectorWristConstants.END_EFFECTOR_VELOCITY_TOLERANCE);
      }
    }   

    public void manualHome() {
      setEncoderPositionInMechanismUnits(0.0);
      isHomed = true;
    }
}

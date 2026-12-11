package frc.robot.subsystems.end_effector;

import org.littletonrobotics.junction.Logger;

import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.base.MotorIO;
import frc.robot.subsystems.base.roller.RollerMotorSubsystem;
import frc.robot.util.ConditionalCallbackManager;

public class EndEffectorRollerSubsystem extends RollerMotorSubsystem {
    private final String logKeyWantedState;
    private final String getLogKeySystemState; 

    public EndEffectorRollerSubsystem(
        RobotState robotState, ConditionalCallbackManager callbackManager, MotorIO rollerMotorIO) {
      super(robotState, callbackManager, rollerMotorIO); 
      this.logKeyWantedState = "Subsystem/EndEffectorRoller/WantedState";
      this.getLogKeySystemState = "Subsystem/EndEffectorRoller/SystemState";
    }   

    public enum WantedState {
      IDLE,
      SCORE
    } 

    public enum SystemState {
      IDLING,
      SCORING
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

    public SystemState handleStateTransition() {
      return switch (wantedState) {
        case IDLE -> SystemState.IDLING;
        case SCORE -> SystemState.SCORING;
      };
    }   

    public void applyState() {
      switch (systemState) {
        case IDLING -> {
          setVoltageOutput(0);
        }
        case SCORING -> {
          setVoltageOutput(Constants.EndEffectorRollerConstants.SCORING_VOLTAGE_OUTPUT);
        }
      }
    }   

    public void setWantedState(WantedState wantedState) {
      this.wantedState = wantedState;
    }    
}

package first.robot.subsystems.elevator;

import org.littletonrobotics.junction.Logger;

import first.robot.Constants;
import first.robot.RobotState;
import first.robot.subsystems.base.MotorIO;
import first.robot.subsystems.base.servo.ServoWithFollowersSubsystem;
import first.robot.util.ConditionalCallbackManager;

public class ElevatorSubsystem extends ServoWithFollowersSubsystem {
    private boolean isHomed = false;
    private static final double zero = Constants.ElevatorConstants.ELEVATOR_ZERO;
    private static final double L1 = Constants.ElevatorConstants.ELEVATOR_L1;
    private static final double L2 = Constants.ElevatorConstants.ELEVATOR_L2;
    private static final double L3 = Constants.ElevatorConstants.ELEVATOR_L3;
    private static final double L4 = Constants.ElevatorConstants.ELEVATOR_L4;
    private static final double barge = Constants.ElevatorConstants.ELEVATOR_BARGE;
    private static final double homingDutyCycle = -0.07;
    private static final double homingVelocityThreshold = 0.1;
    private static final double homingSettleTime = 0.1;
    private static final double homingZero = Constants.ElevatorConstants.ELEVATOR_ZERO;

    private final String logKeyWantedState;
    private final String getLogKeySystemState;

    public ElevatorSubsystem(
            RobotState robotState,
            ConditionalCallbackManager callbackManager,
            MotorIO leaderIO) {
        super(robotState, callbackManager, leaderIO);
        
        this.logKeyWantedState = "Subsystem/Elevator/WantedState";
        this.getLogKeySystemState = "Subsystem/Elevator/SystemState";
    }

    public enum WantedState {
        HOME,
        IDLE,
        L1,
        L2,
        L3,
        L4,
        BARGE
    }

    public enum SystemState {
        HOMING,
        IDLING,
        MOVING_TO_L1,
        MOVING_TO_L2,
        MOVING_TO_L3,
        MOVING_TO_L4,
        MOVING_TO_BARGE
    }

    private SystemState systemState = SystemState.HOMING;
    private WantedState wantedState = WantedState.HOME;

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
            return SystemState.HOMING;
        }

        return switch (wantedState) {
            case HOME -> SystemState.HOMING;
            case IDLE -> SystemState.IDLING;
            case L1 -> SystemState.MOVING_TO_L1;
            case L2 -> SystemState.MOVING_TO_L2;
            case L3 -> SystemState.MOVING_TO_L3;
            case L4 -> SystemState.MOVING_TO_L4;
            case BARGE -> SystemState.MOVING_TO_BARGE;
        };
    }

    public void applyState() {
        switch (systemState) {
            case IDLING -> {
                setMotionMagicSetpoint(zero);
            }
            case MOVING_TO_L1 -> {
                setMotionMagicSetpoint(L1);
            }
            case MOVING_TO_L2 -> {
                setMotionMagicSetpoint(L2);
            }
            case MOVING_TO_L3 -> {
                setMotionMagicSetpoint(L3);
            }
            case MOVING_TO_L4 -> {
                setMotionMagicSetpoint(L4);
            }
            case MOVING_TO_BARGE -> {
                setMotionMagicSetpoint(barge);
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

    public void manualHome() {
        setEncoderPositionInMechanismUnits(0.0);
        isHomed = true;
    }
}

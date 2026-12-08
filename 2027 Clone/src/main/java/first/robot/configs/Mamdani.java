package first.robot.configs;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.robot.Constants;
import first.robot.subsystems.base.servo.ServoWithFollowersSubsystemConfig;
import first.robot.util.CANDeviceID;

public class Mamdani implements RobotConfiguration {
    private final ElevatorConfig elevatorConfig;

    public Mamdani() {
        TalonFXConfiguration elevatorMotorConfigs = 
                ServoWithFollowersSubsystemConfig.createMotorConfiguration(
                        Constants.ElevatorConstants.ELEVATOR_GEAR_RATIO_WITH_UNIT_CONVERSIONS, 
                        Constants.ElevatorConstants.ELEVATOR_ZERO, 
                        Constants.ElevatorConstants.ELEVATOR_BARGE)
                            .withSlot0(new Slot0Configs()
                                    .withKP(Constants.ElevatorConstants.ELEVATOR_KP)
                                    .withKI(Constants.ElevatorConstants.ELEVATOR_KI)
                                    .withKD(Constants.ElevatorConstants.ELEVATOR_KD)
                                    .withKS(Constants.ElevatorConstants.ELEVATOR_KS)
                                    .withKV(Constants.ElevatorConstants.ELEVATOR_KV)
                                    .withKG(Constants.ElevatorConstants.ELEVATOR_KG))
                            .withMotionMagic(new MotionMagicConfigs()
                                    .withMotionMagicCruiseVelocity(Constants.ElevatorConstants.ELEVATOR_MOTIONMAGIC_VEL)
                                    .withMotionMagicAcceleration(Constants.ElevatorConstants.ELEVATOR_MOTIONMAGIC_ACCEL))
                            .withMotorOutput(new MotorOutputConfigs()
                                    .withNeutralMode(NeutralModeValue.Brake)
                                    .withInverted(InvertedValue.Clockwise_Positive))
                            .withCurrentLimits(new CurrentLimitsConfigs()
                                    .withStatorCurrentLimit(Constants.ElevatorConstants.ELEVATOR_STATOR_LIMIT)
                                    .withSupplyCurrentLimit(Constants.ElevatorConstants.ELEVATOR_SUPPLY_LIMIT)
                                    .withStatorCurrentLimitEnable(true)
                                    .withSupplyCurrentLimitEnable(true));
        
        ServoWithFollowersSubsystemConfig leaderElevatorConfig = new ServoWithFollowersSubsystemConfig(
                    "Elevator Leader",
                    new CANDeviceID(41, "rio"),
                    "Meters",
                    elevatorMotorConfigs);

        leaderElevatorConfig.addFollowerConfig(leaderElevatorConfig.new FollowerConfig(
                "Elevator Follower",
                new CANDeviceID(42, "rio"),
                "meters",
                elevatorMotorConfigs,
                MotorAlignmentValue.Opposed 
        ));

        elevatorConfig = new ElevatorConfig(leaderElevatorConfig);
}

    public ElevatorConfig getElevatorConfiguration() {
        return elevatorConfig;
    }
}

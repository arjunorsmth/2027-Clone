package frc.robot.configs;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.Constants;
// import frc.robot.subsystems.base.roller.RollerMotorSubsystemConfig;
// import frc.robot.subsystems.base.servo.ServoMotorSubsystemConfig;
import frc.robot.subsystems.base.servo.ServoWithFollowersSubsystemConfig;
import frc.robot.util.CANDeviceID;

public class Mamdani implements RobotConfiguration {
  private final ElevatorConfig elevatorConfig;
  // private final EndEffectorWristConfig endEffectorWristConfig;
  // private final EndEffectorRollerConfig endEffectorRollerConfig;

  public Mamdani() {
    TalonFXConfiguration elevatorMotorConfigs =
        ServoWithFollowersSubsystemConfig.createMotorConfiguration(
                Constants.ElevatorConstants.ELEVATOR_GEAR_RATIO_WITH_UNIT_CONVERSIONS,
                Constants.ElevatorConstants.ELEVATOR_ZERO,
                Constants.ElevatorConstants.ELEVATOR_BARGE)
            .withSlot0(
                new Slot0Configs()
                    .withKP(Constants.ElevatorConstants.ELEVATOR_KP)
                    .withKI(Constants.ElevatorConstants.ELEVATOR_KI)
                    .withKD(Constants.ElevatorConstants.ELEVATOR_KD)
                    .withKS(Constants.ElevatorConstants.ELEVATOR_KS)
                    .withKV(Constants.ElevatorConstants.ELEVATOR_KV)
                    .withKG(Constants.ElevatorConstants.ELEVATOR_KG))
            .withMotionMagic(
                new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(
                        Constants.ElevatorConstants.ELEVATOR_MOTIONMAGIC_VEL)
                    .withMotionMagicAcceleration(
                        Constants.ElevatorConstants.ELEVATOR_MOTIONMAGIC_ACCEL))
            .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake).withInverted(InvertedValue.Clockwise_Positive))
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Constants.ElevatorConstants.ELEVATOR_STATOR_LIMIT)
                    .withSupplyCurrentLimit(Constants.ElevatorConstants.ELEVATOR_SUPPLY_LIMIT)
                    .withStatorCurrentLimitEnable(true)
                    .withSupplyCurrentLimitEnable(true));

    ServoWithFollowersSubsystemConfig leaderElevatorConfig =
        new ServoWithFollowersSubsystemConfig(
            "Elevator Leader", new CANDeviceID(41, "rio"), "Meters", elevatorMotorConfigs);

    leaderElevatorConfig.addFollowerConfig(
        leaderElevatorConfig
        .new FollowerConfig(
            "Elevator Follower",
            new CANDeviceID(42, "rio"),
            "meters",
            elevatorMotorConfigs,
            MotorAlignmentValue.Opposed));

    elevatorConfig = new ElevatorConfig(leaderElevatorConfig);

    /* TalonFXConfiguration endEffectorWristMotorConfigs =
        ServoWithFollowersSubsystemConfig.createMotorConfiguration(
                Constants.EndEffectorWristConstants.END_EFFECTOR_GEAR_RATIO_WITH_UNIT_CONVERSIONS,
                Constants.EndEffectorWristConstants.END_EFFECTOR_ZERO,
                Constants.EndEffectorWristConstants.END_EFFECTOR_P5)
            .withSlot0(
                new Slot0Configs()
                    .withKP(Constants.EndEffectorWristConstants.END_EFFECTOR_KP)
                    .withKI(Constants.EndEffectorWristConstants.END_EFFECTOR_KI)
                    .withKD(Constants.EndEffectorWristConstants.END_EFFECTOR_KD)
                    .withKS(Constants.EndEffectorWristConstants.END_EFFECTOR_KS)
                    .withKV(Constants.EndEffectorWristConstants.END_EFFECTOR_KV)
                    .withKG(Constants.EndEffectorWristConstants.END_EFFECTOR_KG))
            .withMotionMagic(
                new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(
                        Constants.EndEffectorWristConstants.END_EFFECTOR_MOTIONMAGIC_VEL)
                    .withMotionMagicAcceleration(
                        Constants.EndEffectorWristConstants.END_EFFECTOR_MOTIONMAGIC_ACCEL))
            .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake).withInverted(InvertedValue.Clockwise_Positive))
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Constants.EndEffectorWristConstants.END_EFFECTOR_STATOR_LIMIT)
                    .withSupplyCurrentLimit(Constants.EndEffectorWristConstants.END_EFFECTOR_SUPPLY_LIMIT)
                    .withStatorCurrentLimitEnable(true)
                    .withSupplyCurrentLimitEnable(true));

    ServoMotorSubsystemConfig endEffectorWristSubsystemConfig = new ServoMotorSubsystemConfig(
            "End Effector Wrist Motor", new CANDeviceID(51, "rio"), "Degrees", endEffectorWristMotorConfigs);

    endEffectorWristConfig = new EndEffectorWristConfig(endEffectorWristSubsystemConfig);

    TalonFXConfiguration endEffectorRollerMotorConfig = 
        RollerMotorSubsystemConfig.createMotorConfiguration(
            Constants.EndEffectorRollerConstants.END_EFFECTOR_ROLLER_GEAR_RATIO
        );

    RollerMotorSubsystemConfig endEffectorRollerSubsystemConfig = new RollerMotorSubsystemConfig(
        "End Effector Roller Motor", new CANDeviceID(52, "rio"), "Rotations", endEffectorRollerMotorConfig);

    endEffectorRollerConfig = new EndEffectorRollerConfig(endEffectorRollerSubsystemConfig);
    */
  }

  public ElevatorConfig getElevatorConfiguration() {
    return elevatorConfig;
  }

  /*public EndEffectorWristConfig getEndEffectorWristConfig() {
    return endEffectorWristConfig;
  }

  public EndEffectorRollerConfig getEndEffectorRollerConfig() {
    return endEffectorRollerConfig;
  }*/
}

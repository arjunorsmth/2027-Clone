package frc.robot.subsystems.base.servo;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.subsystems.base.BaseMotorConfig;
import frc.robot.util.CANDeviceID;

/*
 * config class for ServoMotorSubsystem, extends BaseMotorConfig
 */
public class ServoMotorSubsystemConfig extends BaseMotorConfig {
  public static TalonFXConfiguration createMotorConfiguration(
      final double sensorRotationsToMechanismUnitsRatio,
      final double reverseSoftLimitThreshold,
      final double forwardSoftLimitThreshold) {

    return BaseMotorConfig.createMotorConfiguration(sensorRotationsToMechanismUnitsRatio)
        .withSoftwareLimitSwitch(
            new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(forwardSoftLimitThreshold)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(reverseSoftLimitThreshold))
        .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake));
  }

  public ServoMotorSubsystemConfig(
      String motorName,
      final CANDeviceID talonID,
      final String mechanismEndUnit,
      final TalonFXConfiguration motorConfig) {
    super(motorName, talonID, mechanismEndUnit, motorConfig);
  }
}

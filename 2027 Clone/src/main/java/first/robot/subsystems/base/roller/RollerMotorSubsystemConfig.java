package first.robot.subsystems.base.roller;

import first.robot.subsystems.base.BaseMotorConfig;
import first.robot.util.CANDeviceID;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.NeutralModeValue;

/**
 * Configuration class for the RollerMotorSubsystem, extends BaseMotorConfig
 * 
 * @see RollerMotorSubsystem
 * @see BaseMotorConfig
 */
public class RollerMotorSubsystemConfig extends BaseMotorConfig {
    /**
     * Create a {@link TalonFXConfiguration} for the servo
     * using the <code>sensorRotationsToMechanismUnitsRatio</code> and a default rotor-to-sensor ratio.
     * 
     * @param sensorRotationsToMechanismUnitsRatio the ratio of sensor rotations to mechanism units
     * 
     * @return A {@link TalonFXConfiguration}.
     */
    public static TalonFXConfiguration createMotorConfiguration(final double sensorRotationsToMechanismUnitsRatio) {
        return BaseMotorConfig.createMotorConfiguration(sensorRotationsToMechanismUnitsRatio)
                .withSoftwareLimitSwitch(new SoftwareLimitSwitchConfigs()
                        .withForwardSoftLimitEnable(false)
                        .withReverseSoftLimitEnable(false)
                        .withForwardSoftLimitThreshold(Double.POSITIVE_INFINITY)
                        .withReverseSoftLimitThreshold(Double.NEGATIVE_INFINITY))
                .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast));
    }

    /**
     * Defaults: neutral mode: coast, soft limits: disabled, soft limit thresholds: infinity
     */
    public RollerMotorSubsystemConfig(
            String motorName, CANDeviceID talonID, String mechanismEndUnit, TalonFXConfiguration motorConfig) {
        super(motorName, talonID, mechanismEndUnit, motorConfig);
    }
    
}

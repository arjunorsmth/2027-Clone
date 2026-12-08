package first.robot.configs;

import first.robot.subsystems.base.servo.ServoMotorSubsystemConfig;

/**
 * Configuration for the elevator subsystem: servo and motor configs.
 */
public class ElevatorConfig {
    private final ServoMotorSubsystemConfig servoConfig;


    public ElevatorConfig(
            final ServoMotorSubsystemConfig servoConfig) {
        this.servoConfig = servoConfig;
    }

    /**
     * Get the servo subsystem configuration.
     *
     * @return the motor config
     */
    public ServoMotorSubsystemConfig getLeaderConfig() {
        return servoConfig;
    }

}

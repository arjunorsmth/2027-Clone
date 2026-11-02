package first.robot.subsystems.base.roller;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import first.robot.util.CANDeviceID;

/**
 * Configuration class for LEADER motors in RollerWithFollowersSubsystem, contains configuration class for FOLLOWER motors in RollerWithFollowersSubsystem, extends RollerMotorSubsystemConfig
 *
 * @see RollerWithFollowersSubsystem
 * @see RollerMotorSubsystemConfig
 */
public class RollerWithFollowersSubsystemConfig extends RollerMotorSubsystemConfig {
    private final List<FollowerConfig> followerConfigs = new ArrayList<>();

    public RollerWithFollowersSubsystemConfig(
            String motorName, CANDeviceID talonID, String mechanismEndUnit, TalonFXConfiguration motorConfig) {
        super(motorName, talonID, mechanismEndUnit, motorConfig);
    }

    public List<RollerWithFollowersSubsystemConfig.FollowerConfig> getFollowerConfigs() {
        return followerConfigs;
    }

    public void addFollowerConfig(RollerWithFollowersSubsystemConfig.FollowerConfig followerConfig) {
        followerConfigs.add(followerConfig);
    }

    /**
     * Configuration class for FOLLOWER motors in RollerWithFollowersSubsystem.
     *
     * @see RollerWithFollowersSubsystem
     */
    @SuppressWarnings("ClassCanBeStatic")
    public class FollowerConfig extends RollerMotorSubsystemConfig {
        private final MotorAlignmentValue motorAlignment;

        public FollowerConfig(
                String motorName,
                CANDeviceID talonID,
                String mechanismEndUnit,
                TalonFXConfiguration motorConfig,
                MotorAlignmentValue motorAlignment) {
            super(motorName, talonID, mechanismEndUnit, motorConfig);
            this.motorAlignment = motorAlignment;
        }
        
        public FollowerConfig withTalonFX(TalonFXConfiguration motorConfig) {
            this.setMotorConfiguration(motorConfig);
            return this;
        }

        public MotorAlignmentValue getMotorAlignment() {
            return motorAlignment;
        }
    }
}

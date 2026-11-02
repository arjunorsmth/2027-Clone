package first.robot.subsystems.base.roller;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.robot.subsystems.base.MotorIO;
import first.robot.subsystems.base.MotorIOInputsAutoLogged;
import first.robot.util.ConditionalCallbackManager;
import first.robot.util.DelayedBatchSignalLogger;

/**
 * Base Subsystem for subsystems that are characterized by velocity/voltage control and do not have max/min position
 * @see RollerMotorSubsystemConfig
 * @apiNote YOU MUST use RollerMotorSubsystemConfig when creating the IO
 */
public class RollerMotorSubsystem extends SubsystemBase{
    private final MotorIO io;
    private final MotorIOInputsAutoLogged inputs;
    private double mechanismVelocityPerSecondSetpoint = 0.0;
    protected final String motorName;

    private final String logKeySetOpenLoopDutyCycle;
    private final String logKeySetVoltageOutput;
    private final String logKeySetNeutralMode;
    private final String logKeySetMechanismVelocityPerSecondSetpoint;

    public RollerMotorSubsystem(RobotState robotState, ConditionalCallbackManager callbackManager, MotorIO io) {
        super(io.getConfig().getMotorName());
        DelayedBatchSignalLogger.getInstance()
                .writeString(
                        "Phoenix6/TalonFX-" + io.getConfig().getTalonCANID().getDeviceNumber() + "-Name",
                        io.getConfig().getMotorName());
        this.motorName = getName();

        this.io = io;
        this.inputs = new MotorIOInputsAutoLogged();

        logKeySetOpenLoopDutyCycle = motorName + "/API/setOpenLoopDutyCycle/dutyCycle";
        logKeySetVoltageOutput = motorName + "/API/setVoltageOutput/voltage";
        logKeySetNeutralMode = motorName + "/API/setNeutralMode/neutralMode";
        logKeySetMechanismVelocityPerSecondSetpoint = motorName + "/API/setMechanismVelocityPerSecondSetpoint/mechanismVelocityPerSecond";
        callbackManager.registerCallback(() -> Logger.processInputs(motorName, inputs));
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
    }

    public void setMotionMagicConfig(MotionMagicConfigs config) {
        io.setMotionMagicConfig(config);
    }

    /* Sets motor to a percent of available voltage */
    public void setOpenLoopDutyCycle(double dutyCycle) {
        io.setOpenLoopDutyCycle(dutyCycle);
        Logger.recordOutput(logKeySetOpenLoopDutyCycle, dutyCycle);
    }

    public void setVoltageOutput(double voltage) {
        io.setVoltageOutput(voltage);
        Logger.recordOutput(logKeySetVoltageOutput, voltage);
    }

    public void setNeutralMode(NeutralModeValue neutralMode) {
        io.setNeutralMode(neutralMode);
        Logger.recordOutput(logKeySetNeutralMode, neutralMode);
    }

    public void setMechanismVelocityPerSecondSetpoint(double velocityPerSecond) {
        setMechanismVelocityPerSecondSetpoint(velocityPerSecond, 0);
    }

    public void setMechanismVelocityPerSecondSetpoint(double velocityPerSecond, int slot) {
        mechanismVelocityPerSecondSetpoint = velocityPerSecond;
        Logger.recordOutput(logKeySetMechanismVelocityPerSecondSetpoint, velocityPerSecond);
        io.setMechanismVelocityPerSecondSetpoint(velocityPerSecond, slot);
    }

    public MotorIO getIO() {
        return io;
    }

    public MotorIOInputsAutoLogged getInputs() {
        return inputs;
    }

    public double getCurrentMotorVoltage() {
        return inputs.motorVoltage;
    }

    public double getCurrentMotorVelocityPerSecond() {
        return inputs.motorVelocityRPS;
    }

    public double getCurrentMechanismVelocityPerSecond() {
        return inputs.mechanismVelocityPerSecondInMechanismUnits;
    }

    public double getMechanismVelocityPerSecondSetpoint() {
        return mechanismVelocityPerSecondSetpoint;
    }
}

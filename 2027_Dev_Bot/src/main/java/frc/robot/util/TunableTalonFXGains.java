
package frc.robot.util;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.TalonFX;

public class TunableTalonFXGains {
    private final TalonFX talon;
    private final Slot0Configs slot0;

    private final LoggedTunableNumber kP;
    private final LoggedTunableNumber kI;
    private final LoggedTunableNumber kD;
    private final LoggedTunableNumber kS;
    private final LoggedTunableNumber kV;
    private final LoggedTunableNumber kA;
    private final LoggedTunableNumber kG;

    public TunableTalonFXGains(
            String name,
            TalonFX talon,
            Slot0Configs initialConfig) {

        this.talon = talon;
        this.slot0 = initialConfig;

        kP = new LoggedTunableNumber(name + "/kP", slot0.kP);
        kI = new LoggedTunableNumber(name + "/kI", slot0.kI);
        kD = new LoggedTunableNumber(name + "/kD", slot0.kD);
        kS = new LoggedTunableNumber(name + "/kS", slot0.kS);
        kV = new LoggedTunableNumber(name + "/kV", slot0.kV);
        kA = new LoggedTunableNumber(name + "/kA", slot0.kA);
        kG = new LoggedTunableNumber(name + "/kG", slot0.kG);
    }

    public void update() {
        LoggedTunableNumber.ifChanged(
            hashCode(),
            values -> {
                slot0.kP = values[0];
                slot0.kI = values[1];
                slot0.kD = values[2];
                slot0.kS = values[3];
                slot0.kV = values[4];
                slot0.kA = values[5];
                slot0.kG = values[6];

                talon.getConfigurator().apply(slot0);
            },
            kP, kI, kD, kS, kV, kA, kG
        );
    }
}

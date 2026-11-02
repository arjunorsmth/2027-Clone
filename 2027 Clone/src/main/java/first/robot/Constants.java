package first.robot;

public class Constants {
    
    @SuppressWarnings("unused")
    public enum Mode {
        /**
         * Running on a real robot.
         */
        REAL,

        /**
         * Running a physics simulator.
         */
        SIM,

        /**
         * Replaying from a log file.
         */
        REPLAY       
    }

    public static final boolean useMapleSim = false;
    public static final boolean tuningMode = false;
    public static boolean disableHAL = false;

    public static class BaseSubsystems {
        public static final double BASE_MOTOR_DEFAULT_ROTOR_TO_SENSOR_RATIO = 1.0;
    }
}

package common;

import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;

/**
 * Static utility class for managing alliance selection and blackboard persistence.
 */
public final class Alliance {

    public enum Type { RED, BLUE }

    public static final String BLUE = Type.BLUE.name();
    public static final String RED = Type.RED.name();

    /**
     * Store the alliance setting in the blackboard.
     *
     * @param alliance The alliance Type enum (RED or BLUE)
     */
    public static void set(Type alliance) {
        if (alliance != null) {
            set(alliance.name());
        }
    }

    /**
     * Store the alliance setting in the blackboard.
     *
     * @param alliance The alliance name String ("RED" or "BLUE")
     */
    public static void set(String alliance) {
        if (alliance != null) {
            blackboard.put(Config.ALLIANCE_KEY, alliance);
        }
    }

    /**
     * Retrieve the stored alliance name from the blackboard.
     *
     * @return The alliance String ("RED" or "BLUE"), or default "BLUE" if not set.
     */
    public static String get() {
        Object value = blackboard.get(Config.ALLIANCE_KEY);
        return (value != null) ? value.toString() : BLUE;
    }

    /**
     * Checks if the alliance has been configured in the blackboard.
     *
     * @return true if set, false otherwise
     */
    public static boolean isSet() {
        return blackboard.containsKey(Config.ALLIANCE_KEY);
    }

    /**
     * Checks if the current alliance is Red.
     *
     * @return true if Red alliance, false otherwise
     */
    public static boolean isRed() {
        return RED.equalsIgnoreCase(get());
    }

    /**
     * Checks if the current alliance is Blue.
     *
     * @return true if Blue alliance, false otherwise
     */
    public static boolean isBlue() {
        return BLUE.equalsIgnoreCase(get());
    }
}
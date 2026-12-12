package common;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.util.ArrayList;

public class Settings {
    //private static final String settingsPath = String.format("%s%s", AppUtil.FIRST_FOLDER.getAbsolutePath(), "/settings/Config.txt");
    private static final String settingsDir = String.format("%s/%s/", AppUtil.FIRST_FOLDER.getAbsolutePath(), "settings");

    public static class MotorSettings {
        String      name;
        int         home;
        int         target;

        private MotorSettings (String name, int home, int target) {
            this.name = name;
            this.home = home;
            this.target = target;
        }
    }

    public static class RobotSettings {
        public double speedMin;
        public double speedMax;
        public double luancherSpeed;
        public double strafeFactor;
        public double turnFactor;
    }

    RobotSettings robotSettings;
    MotorSettings motorSettings[];
    ArrayList<MotorSettings> m;

    public static Settings settings;

    private static void initSettings () {
        settings = new Settings();

        settings.robotSettings = new RobotSettings();
        settings.robotSettings.speedMin = 0.2;
        settings.robotSettings.speedMax = 0.95;
        settings.robotSettings.luancherSpeed = 1;
        settings.robotSettings.strafeFactor = 1;
        settings.robotSettings.turnFactor = 10;

        settings.motorSettings = new MotorSettings[3];
        settings.motorSettings[0] = new MotorSettings("motorOne", 100, 200);
        settings.motorSettings[1] = new MotorSettings("motorTwo", 100, 200);

        settings.m = new ArrayList<>();
        settings.m.add(new MotorSettings("motorThree", 100, 200));
        //settings.m.add(new MotorSettings("motorFour", 100, 200));
    }

    private static String getSettingsPath (String extension) {

        return String.format("%s%s.%s", settingsDir, "RobotSettings", extension);
    }

    private static void makeSettingsDirectory() {

        // create the directory if it does not exist.
        File directory = new File(settingsDir);
        boolean exist = directory.exists();

        if (! exist ) {
            boolean created = directory.mkdir();
            if (! created) {
                Logger.warning("could not create directory %s", settingsDir);
            }
        }
    }

    private static void readSettings() {

        if (settings == null) {
            try {
                String settingsPath = getSettingsPath("txt");
                BufferedReader br = new BufferedReader(new FileReader(settingsPath));
                settings = new Gson().fromJson(br, Settings.class);
            } catch (Exception e) {
                Logger.error(e, "Error reading settings");
                initSettings();
            }
        }
    }

    public static void writeSettings ()  {

        try {
            String settingsPath = getSettingsPath("txt");
            File file = new File(settingsPath);
            Logger.message("%s exist is %b", settingsPath, file.exists());
            if (file.exists()) {
                String path = getSettingsPath("bak");
                boolean renamed = file.renameTo(new File(path));
                if (renamed)
                    Logger.message("%s renamed to %s", settingsPath, path);
            }

            makeSettingsDirectory();

            Gson gson = new GsonBuilder().setPrettyPrinting().create();
            FileWriter f = new FileWriter(settingsPath, false);

            gson.toJson(settings, f);
            f.flush();
            f.close();

        } catch (Exception e) {
            Logger.error(e, "Error writing settings");
        }
    }

    public static double getLauncherSpeed() {
        readSettings();
        return settings.robotSettings.luancherSpeed;
    }

    public static double getStrafeFactor() {
        readSettings();
        return settings.robotSettings.strafeFactor;
    }

    public static double getTurnFactor() {
        readSettings();
        return settings.robotSettings.turnFactor;
    }

}

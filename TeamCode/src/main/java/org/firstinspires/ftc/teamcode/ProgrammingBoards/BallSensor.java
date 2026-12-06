package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

//color sensor "colorSensor" on i2c bus 1, tells what color ball is in the intake
@Config
public class BallSensor {
    //edit these live in the dashboard config tab
    public static boolean readSensor = true; //false skips reading the sensor, for testing
    public static double readEveryMs = 50; //only reads the sensor this often
    public static double gain = 10; //makes the sensor brighter, raise if colors read too dark

    //a color only counts when it is this colorful and this bright, 0 to 1
    public static double minSaturation = 0.4;
    public static double minBrightness = 0.1;

    //intake timing, used by the teleops and autons
    public static double rejectTime = 0.3; //seconds it keeps outtaking after red or blue is gone

    //hue ranges in degrees, 0 to 360
    public static double redMax = 45; //red is 0 up to this, reads about 22.5
    public static double redMin = 330; //and this up to 360
    public static double yellowMin = 60; //reads about 93
    public static double yellowMax = 130;
    public static double blueMin = 210; //reads about 260
    public static double blueMax = 310;

    public static final int NONE = 0;
    public static final int RED = 1;
    public static final int BLUE = 2;
    public static final int YELLOW = 3;

    private final NormalizedColorSensor sensor;
    private final float[] hsv = new float[3];
    private final ElapsedTime readTimer = new ElapsedTime();
    private int lastColor = NONE;
    private double lastGain = -1; //gain last sent to the sensor

    public BallSensor(HardwareMap hardwareMap) {
        sensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
    }

    //reads the sensor, returns NONE, RED, BLUE or YELLOW
    public int getColor() {
        if (!readSensor) {
            return NONE;
        }
        //too soon, gives back the last reading
        if (readTimer.milliseconds() < readEveryMs) {
            return lastColor;
        }
        readTimer.reset();
        lastColor = readColor();
        return lastColor;
    }

    private int readColor() {
        //only sends the gain when it changes, saves a slow sensor write every read
        if (gain != lastGain) {
            sensor.setGain((float) gain);
            lastGain = gain;
        }
        NormalizedRGBA rgba = sensor.getNormalizedColors();
        Color.colorToHSV(rgba.toColor(), hsv);
        double hue = hsv[0];
        if (hsv[1] < minSaturation || hsv[2] < minBrightness) {
            return NONE;
        }
        if (hue <= redMax || hue >= redMin) {
            return RED;
        }
        if (hue >= yellowMin && hue <= yellowMax) {
            return YELLOW;
        }
        if (hue >= blueMin && hue <= blueMax) {
            return BLUE;
        }
        return NONE;
    }

    //hue, saturation and brightness from the last reading, for tuning the ranges
    public double getHue() {
        return hsv[0];
    }

    public double getSaturation() {
        return hsv[1];
    }

    public double getBrightness() {
        return hsv[2];
    }
}

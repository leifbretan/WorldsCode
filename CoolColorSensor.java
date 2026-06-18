package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

public class CoolColorSensor {
    NormalizedColorSensor centerColorSensor;
    NormalizedColorSensor leftColorSensor;
    NormalizedColorSensor rightColorSensor;
    NormalizedColorSensor centerColorSensor2;

    double centerRed;
    double centerGreen;
    double centerBlue;
    double centerAlpha;

    double centerRed2;
    double centerGreen2;
    double centerBlue2;
    double centerAlpha2;

    double rightRed;
    double rightGreen;
    double rightBlue;
    double rightAlpha;

    public CoolColorSensor(HardwareMap hardwareMap){
        centerColorSensor = hardwareMap.get(NormalizedColorSensor.class, "centerColorSensor");
        centerColorSensor2 = hardwareMap.get(NormalizedColorSensor.class, "centerColorSensor2");

        NormalizedRGBA centerColors = centerColorSensor.getNormalizedColors();

        centerRed = centerColors.red / centerColors.alpha;
        centerGreen = centerColors.red / centerColors.alpha;
        centerBlue = centerColors.red / centerColors.alpha;
        centerAlpha = centerColors.alpha;

        NormalizedRGBA CenterColors2 = centerColorSensor2.getNormalizedColors();

        centerRed2 = CenterColors2.red / CenterColors2.alpha;
        centerGreen2 = CenterColors2.red / CenterColors2.alpha;
        centerBlue2 = CenterColors2.red / CenterColors2.alpha;
        centerAlpha2 = CenterColors2.alpha;
    }

    public double getCenterRed() {
        return centerRed;}
    public double getCenterGreen() {
        return centerGreen;}
    public double getCenterBlue() {
        return centerBlue;}
    public double getCenterAlpha() {
        return centerAlpha;}

    public double getCenterRed2() {
        return centerRed2;}
    public double getCenterGreen2() {
        return centerGreen2;}
    public double getCenterBlue2() {
        return centerBlue2;}
    public double getCenterAlpha2() {
        return centerAlpha2;}
}

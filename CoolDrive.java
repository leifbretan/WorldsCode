package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.CoolAutoBlue.Headingkd;
import static org.firstinspires.ftc.teamcode.CoolAutoBlue.Headingki;
import static org.firstinspires.ftc.teamcode.CoolAutoBlue.Headingkp;
import static org.firstinspires.ftc.teamcode.CoolAutoBlue.Xkd;
import static org.firstinspires.ftc.teamcode.CoolAutoBlue.Xkp;
import static org.firstinspires.ftc.teamcode.CoolAutoBlue.Ykd;
import static org.firstinspires.ftc.teamcode.CoolAutoBlue.Ykp;

import com.arcrobotics.ftclib.geometry.Vector2d;
import com.qualcomm.robotcore.util.ElapsedTime;

public class CoolDrive {
    Vector2d rotatedVector;
    Vector2d driveVector;
    ElapsedTime timer;
    CoolNormalization Normalization;

    double driveFr;
    double driveBr;
    double driveFl;
    double driveBl;

    double headingError;
    double XError;
    double YError;

    double XCorrection;
    double YCorrection;
    double HeadingCorrection;

    double lastErrorHeading;
    double XlastError;
    double YlastError;

    double Headingderivative;
    double XDerivative;
    double YDerivative;

    double Headingintegral;

    double Headingkp = 2;
    double Headingki = 0.003;
    double Headingkd = 0.15;

    double Ykp = 0.3;
    double Ykd = 0.04;

    double Xkp = 0.45;
    double Xkd = 0.045;

    double XDiffVariable;
    double YDiffVariable;
    double denominator;

    public CoolDrive(double XTarget, double YTarget, double HeadingTarget, double XCurrent, double YCurrent, double currentHeading, double headingCurrent, double lastErrorX, double lastErrorY, double headingLastError, double timer) {

        XDiffVariable = XTarget - XCurrent;
        YDiffVariable = YTarget - YCurrent;
        headingError = HeadingTarget - headingCurrent;

        XlastError = lastErrorX;
        YlastError = lastErrorY;
        lastErrorHeading = headingLastError;

//        Headingkp = Headingkp(); //Use for tuning
//        Headingki = Headingki(); //Use for tuning
//        Headingkd = Headingkd(); //Use for tuning
//        Xkp = Xkp(); //Use for tuning
//        Xkd = Xkd(); //Use for tuning
//        Ykp = Ykp(); //Use for tuning
//        Ykd = Ykd(); //Use for tuning

        driveVector = new Vector2d(XDiffVariable, YDiffVariable);
        rotatedVector = driveVector.rotateBy(-currentHeading);

        Normalization = new CoolNormalization(headingError);
        headingError = Normalization.getHeading();

        Headingintegral = lastErrorHeading + headingError;
        Headingderivative = (headingError - lastErrorHeading) / timer;
        HeadingCorrection = (headingError * Headingkp) + (Headingintegral * Headingki) + (Headingderivative * Headingkd);
        lastErrorHeading = headingError;

        YError = rotatedVector.getY(); //use YDiffVariable for tuning
        YDerivative = (YError - YlastError) / timer;
        YCorrection = (YError * Ykp) + (YDerivative * Ykd);
        YlastError = YError;

        XError = rotatedVector.getX(); //use XDiffVariable for tuning
        XDerivative = (XError - XlastError) / timer;
        XCorrection = (XError * Xkp) + (XDerivative * Xkd);
        XlastError = XError;

        denominator = Math.max(Math.abs(YCorrection) + Math.abs(XCorrection) + Math.abs(HeadingCorrection), 1);

        driveFr = ((YCorrection - XCorrection + HeadingCorrection) / denominator);
        driveBr = ((YCorrection + XCorrection + HeadingCorrection) / denominator);
        driveFl = ((YCorrection + XCorrection - HeadingCorrection) / denominator);
        driveBl = ((YCorrection - XCorrection - HeadingCorrection) / denominator);

//        driveFr = (-XCorrection + HeadingCorrection);
//        driveBr = (XCorrection + HeadingCorrection);
//        driveFl = (XCorrection - HeadingCorrection);
//        driveBl = (-XCorrection - HeadingCorrection);

//        driveFr = (YCorrection + HeadingCorrection);
//        driveBr = (YCorrection + HeadingCorrection);
//        driveFl = (YCorrection - HeadingCorrection);
//        driveBl = (YCorrection - HeadingCorrection);

//        driveFr = (HeadingCorrection); //Start with heading when tuning
//        driveBr = (HeadingCorrection);
//        driveFl = (-HeadingCorrection);
//        driveBl = (-HeadingCorrection);

    }
    public double getFr() {
        return driveFr;}
    public double getFl() {
        return driveFl;}
    public double getBr() {
        return driveBr;}
    public double getBl() {
        return driveBl;}
    public double getlastErrorX() {
        return XlastError;}
    public double getlastErrorY() {
        return YlastError;}
    public double getlastErrorHeading() {
        return lastErrorHeading;}
    public double getXCorrection(){
        return XCorrection;}
    public double getYCorrection(){
        return YCorrection;
    }
}
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;


@Config
@TeleOp (name = "CoolAutoRedFar15Ball", group = "AutoCorrection")
public class CoolAutoRedFar15Ball extends OpMode {
    GoBildaPinpointDriver odo;
    FtcDashboard Dashboard;
    CoolDrive Drive;
    CoolSorter sorter;
    CoolLimelight limelight;
    CoolNormalization normalization;
    CoolColorSensor colorSensor;
    DcMotorEx driveFR;
    DcMotorEx driveFL;
    DcMotorEx driveBR;
    DcMotorEx driveBL;
    ElapsedTime timer = new ElapsedTime();
    ElapsedTime waitTimer = new ElapsedTime();
    ElapsedTime matchTimer = new ElapsedTime();
    ElapsedTime spindexerTimer = new ElapsedTime();
    DcMotorEx intake;
    DcMotorEx flywheel;
    Servo spindexer;
    Servo bottomGate;
    Servo topGate;
    Servo pushArm;
    Servo adjustableRamp;
    Servo limelightMount;
    Limelight3A Limelight;
    public static double Headingkp = 2;
    public static double Headingki = 0.003;
    public static double Headingkd = 0.15;

    public static double Ykp = 0.3;
    public static double Ykd = 0.04;

    public static double Xkp = 0.45;
    public static double Xkd = 0.045;

    double headingCurrent = 0;
    double XCurrent = 0;
    double YCurrent = 0;
    double currentHeading = 0;
    double speed = 1; //Don't set to more than 1

    double XThreshold = 0.4; //0.25;
    double YThreshold = 0.4; //0.25
    double HeadingThreshold = 0.1;
    double driveFr = 0;
    double driveFl = 0;
    double driveBr = 0;
    double driveBl = 0;

    double headingTarget = 0; //Set to first target point's coordinate if needed
    double XTarget = 0; //Set to first target point's coordinate if needed
    double YTarget = 0; //Set to first target point's coordinate if needed

    double XDiff() {return (XTarget - XCurrent);}
    double YDiff() {return (YTarget - YCurrent);}
    double headingError() {return (headingTarget - headingCurrent);}

    double lastErrorX = 0;
    double lastErrorY = 0;
    double lastErrorHeading = 0;
    double shooterEncoder;
    double lastShooterEncoder;
    public static double shooterKp = 0.003;
    public static double targetVelocity = 1270;
    double currentVelocity;
    double velocityError;
    public static double spindexerOutake1 = 0.81;
    public static double spindexerOutake2 = 0.5;
    public static double spindexerOutake3 = 0.2;
    public static double spindexerIntake1 = 0.35;
    public static double spindexerIntake2 = 0.67;
    public static double spindexerIntake3 = 0.965;
    public static double adjustableRampMain = 0.65;
    public static double pushArmIn = 0.3825;
    public static double pushArmOut = 0.215;
    public static double bottomGateOpen = 0.58;
    public static double bottomGateClosed = 0.43;
    public static double spindexerPos;
    public static double pushArmPos;
    public static double adjustableRampPos;
    public static double bottomGatePos;
    double centerAlpha;
    double centerGreen;
    double leftGreen;
    double rightGreen;
    double targetMotif = 0;
    double limelightMountPos;
    double limelightX;
    double spindexerCurrentPos;

    public enum DriveState{
        Point1, Point2, Point3, Point4, Point5, Point6, Point7, Point8, Point9, Point10, Point11, Point12, Point13, Point14, Point15, Point16, Point17, Point18, Point19, Point20, Point21, Point22, Point23, Point24, Point25, Point26, Point27, Point28, Point29, Point30, Point31, Point32, Point33, Point34, Point35, Point36, Point37, Point38, Point39, Point40, Point41, Point42, Point43, Point44, Point45, Point46, Point47, Point48, Point49, Point50, Point51, Point52, Point53
    }
    public enum ShooterState{
        shooting, notShooting}
    ShooterState shooterState;
    DriveState start;

    public void init(){
        driveFR = hardwareMap.get(DcMotorEx.class, "rightFront");
        driveBR = hardwareMap.get(DcMotorEx.class, "rightRear");
        driveFL = hardwareMap.get(DcMotorEx.class, "leftFront");
        driveBL = hardwareMap.get(DcMotorEx.class, "leftRear");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");

        spindexer = hardwareMap.get(Servo.class, "spindexer");
        adjustableRamp = hardwareMap.get(Servo.class, "adjustableRamp");
        pushArm = hardwareMap.get(Servo.class, "pushArm");
        bottomGate = hardwareMap.get(Servo.class, "bottomGate");
        topGate = hardwareMap.get(Servo.class, "topGate");
        limelightMount = hardwareMap.get(Servo.class, "limelightMount");

        Limelight = hardwareMap.get(Limelight3A.class, "limelight");
        Limelight.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        Limelight.start();

        driveFR.setDirection(DcMotorSimple.Direction.REVERSE);
        driveBR.setDirection(DcMotorSimple.Direction.REVERSE);

        driveFR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveBR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveFL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveBL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setOffsets(-155.575,-177.8);
        odo.resetPosAndIMU();

        Dashboard = FtcDashboard.getInstance();
        start = DriveState.Point1;
        shooterState = ShooterState.notShooting;

        spindexerPos = spindexerIntake1;
        pushArmPos = pushArmIn;
        adjustableRampPos = adjustableRampMain;
        bottomGatePos = bottomGateClosed;

        spindexer.setPosition(spindexerPos);
        pushArm.setPosition(pushArmPos);
        adjustableRamp.setPosition(adjustableRampPos);
        bottomGate.setPosition(bottomGatePos);

        limelightMountPos = 0.3;
        limelightMount.setPosition(limelightMountPos);
    }
    public void start(){
        timer.reset();
        waitTimer.reset();
        matchTimer.reset();}
    public void loop(){
        odo.update();

        limelightMount.setPosition(limelightMountPos);

        headingCurrent = odo.getHeading();
        normalization = new CoolNormalization(headingCurrent);
        headingCurrent = normalization.getHeading();
        currentHeading = (headingCurrent * 180) / Math.PI;

        YCurrent = odo.getPosX() / 25.4;
        XCurrent = -odo.getPosY() / 25.4;

        Drive = new CoolDrive(XTarget, YTarget, headingTarget, XCurrent, YCurrent, currentHeading, headingCurrent, lastErrorX, lastErrorY, lastErrorHeading, timer.seconds());
        driveFr = Drive.getFr();
        driveFl = Drive.getFl();
        driveBr = Drive.getBr();
        driveBl = Drive.getBl();
        lastErrorX = Drive.getlastErrorX();
        lastErrorY = Drive.getlastErrorY();
        lastErrorHeading = Drive.getlastErrorHeading();

        switch (shooterState){
            case shooting:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;

                flywheel.setPower(1 + (velocityError * shooterKp));

                lastShooterEncoder = shooterEncoder;
                break;

            case notShooting:
                flywheel.setPower(0);
                break;}

        timer.reset();

        driveFR.setPower(driveFr * speed);
        driveFL.setPower(driveFl * speed);
        driveBR.setPower(driveBr * speed);
        driveBL.setPower(driveBl * speed);

        spindexer.setPosition(spindexerPos);
        pushArm.setPosition(pushArmPos);
        adjustableRamp.setPosition(adjustableRampPos);
        bottomGate.setPosition(bottomGatePos);

        colorSensor = new CoolColorSensor(hardwareMap);
        centerAlpha = colorSensor.getCenterAlpha();


        switch (start){

            case Point1:
                YTarget = 5;
                XTarget = 3;
                headingTarget = -0.435;

                shooterState = ShooterState.shooting;

                spindexerPos = spindexerIntake1;
                pushArmPos = pushArmIn;
                adjustableRampPos = adjustableRampMain;
                bottomGatePos = bottomGateClosed;


                if(Math.abs(XDiff()) < XThreshold && Math.abs(YDiff()) < YThreshold && Math.abs(headingError()) < HeadingThreshold){
                    targetMotif = 1;
                    waitTimer.reset();
                    start = DriveState.Point2;}
                break;

            case Point2:
                Limelight.stop();

                if((waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity) || waitTimer.seconds() > 5){
                    spindexerPos = spindexerOutake3;
                    waitTimer.reset();
                    start = DriveState.Point52;}
                break;

            case Point52:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmOut;
                    waitTimer.reset();
                    start = DriveState.Point3;}
                break;

            case Point3:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point4;}
                break;

            case Point4:
                if(waitTimer.seconds() > 0.1){
                    spindexerPos = spindexerOutake2;
                    waitTimer.reset();
                    start = DriveState.Point5;}
                break;

            case Point5:
                if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                    pushArmPos = pushArmOut;
                    waitTimer.reset();
                    start = DriveState.Point6;}
                break;

            case Point6:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point7;}
                break;

            case Point7:
                if(waitTimer.seconds() > 0.1){
                    spindexerPos = spindexerOutake1;
                    waitTimer.reset();
                    start = DriveState.Point8;}
                break;

            case Point8:
                if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                    pushArmPos = pushArmOut;
                    waitTimer.reset();
                    start = DriveState.Point9;}
                break;

            case Point9:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point10;}
                break;

            case Point10:
                YTarget = 27;
                XTarget = 15;
                headingTarget = -Math.PI / 2;

                if(waitTimer.seconds() > 1.5){
                    waitTimer.reset();
                    start = DriveState.Point11;}

                spindexerPos = spindexerIntake3;
                intake.setPower(1);
                bottomGatePos = bottomGateOpen;
                if(Math.abs(XDiff()) < XThreshold && Math.abs(YDiff()) < YThreshold && Math.abs(headingError()) < HeadingThreshold){
                    waitTimer.reset();
                    start = DriveState.Point11;}

                break;

            case Point11:
                YTarget = 27; //4 Field 2
                XTarget = 44;
                headingTarget = -Math.PI / 2;

                if(waitTimer.seconds() > 1){
                    waitTimer.reset();
                    start = DriveState.Point12;}

                if(waitTimer.seconds() > 0.5 && Math.abs(XDiff()) < XThreshold && Math.abs(YDiff()) < YThreshold && Math.abs(headingError()) < HeadingThreshold){
                    waitTimer.reset();
                    start = DriveState.Point12;}
                break;

            case Point12:
                YTarget = 5;
                XTarget = 3;
                headingTarget = -0.435;

                if(spindexerPos == spindexerIntake3){
                    if((centerAlpha > 0.2 && waitTimer.seconds() > 0.25) || (waitTimer.seconds() > 0.5)){
                        waitTimer.reset();
                        spindexerPos = spindexerIntake2;}}
                if(spindexerPos == spindexerIntake2){
                    if((centerAlpha > 0.2 && waitTimer.seconds() > 0.25) || (waitTimer.seconds() > 0.5)){
                        waitTimer.reset();
                        spindexerPos = spindexerIntake1;}}
                if(spindexerPos == spindexerIntake1){
                    if(centerAlpha > 0.2 && waitTimer.seconds() > 0.25){
                        bottomGatePos = bottomGateClosed;
                        intake.setPower(-1);}}

                shooterState = ShooterState.shooting;

                if(waitTimer.seconds() > 2){
                    sorter = new CoolSorter(centerGreen, leftGreen, rightGreen, targetMotif);

                    if(spindexerPos == spindexerIntake1){
                        spindexerCurrentPos = 1;}
                    if(spindexerPos == spindexerIntake2){
                        spindexerCurrentPos = 2;}
                    if(spindexerPos == spindexerIntake3){
                        spindexerCurrentPos = 3;}

                    spindexerPos = spindexerOutake3;
                    waitTimer.reset();
                    start = DriveState.Point13;}

                if(Math.abs(XDiff()) < XThreshold && Math.abs(YDiff()) < YThreshold && Math.abs(headingError()) < HeadingThreshold){
                    sorter = new CoolSorter(centerGreen, leftGreen, rightGreen, targetMotif);

                    if(spindexerPos == spindexerIntake1){
                        spindexerCurrentPos = 1;}
                    if(spindexerPos == spindexerIntake2){
                        spindexerCurrentPos = 2;}
                    if(spindexerPos == spindexerIntake3){
                        spindexerCurrentPos = 3;}

                    spindexerPos = spindexerOutake3;
                    waitTimer.reset();
                    start = DriveState.Point13;}
                break;

            case Point13:
                if(spindexerCurrentPos == 1){
                    if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                        pushArmPos = pushArmOut;
                        waitTimer.reset();
                        start = DriveState.Point14;}}

                if(spindexerCurrentPos == 2){
                    if(waitTimer.seconds() > 0.3 && currentVelocity > targetVelocity){
                        pushArmPos = pushArmOut;
                        waitTimer.reset();
                        start = DriveState.Point14;}}

                if(spindexerCurrentPos == 3){
                    if(waitTimer.seconds() > 0.5 && currentVelocity > targetVelocity){
                        pushArmPos = pushArmOut;
                        waitTimer.reset();
                        start = DriveState.Point14;}}
                break;

            case Point14:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point15;}
                break;

            case Point15:
                if(waitTimer.seconds() > 0.1){
                    spindexerPos = spindexerOutake2;
                    waitTimer.reset();
                    start = DriveState.Point16;}
                break;

            case Point16:
                if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                    pushArmPos = pushArmOut;
                    waitTimer.reset();
                    start = DriveState.Point17;}
                break;

            case Point17:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point18;}
                break;

            case Point18:
                if(waitTimer.seconds() > 0.1){
                    spindexerPos = spindexerOutake1;
                    waitTimer.reset();
                    start = DriveState.Point19;}
                break;

            case Point19:
                if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                    pushArmPos = pushArmOut;
                    waitTimer.reset();
                    start = DriveState.Point20;}
                break;

            case Point20:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point21;}
                break;

            case Point21:
                if(matchTimer.seconds() < 12){
                    YTarget = 1;
                    XTarget = 8;
                    headingTarget = -Math.PI / 2;}

                if(matchTimer.seconds() > 12){
                    YTarget = 30; //20 Change this number to 25 or 20 if you and fractal fusion interfere at the gate
                    XTarget = 45;
                    headingTarget = -Math.PI * 3/4;}

                if(matchTimer.seconds() < 12 && waitTimer.seconds() > 0.5){
                    waitTimer.reset();
                    start = DriveState.Point22;}

                if(matchTimer.seconds() > 12 && waitTimer.seconds() > 1.5){
                    waitTimer.reset();
                    start = DriveState.Point22;}

                spindexerPos = spindexerIntake3;
                intake.setPower(1);
                bottomGatePos = bottomGateOpen;
                if(Math.abs(XDiff()) < XThreshold && Math.abs(YDiff()) < YThreshold && Math.abs(headingError()) < HeadingThreshold){
                    waitTimer.reset();
                    start = DriveState.Point22;}

                break;

            case Point22:
                if(matchTimer.seconds() < 15){
                    YTarget = 1;
                    XTarget = 52;
                    headingTarget = -Math.PI/2;}

                if(matchTimer.seconds() > 15){
                    YTarget = 1;
                    XTarget = 52;
                    headingTarget = -Math.PI;}

                if(matchTimer.seconds() < 15 && waitTimer.seconds() > 1.5){
                    waitTimer.reset();
                    start = DriveState.Point23;}

                if(matchTimer.seconds() > 15 && waitTimer.seconds() > 1.5){
                    waitTimer.reset();
                    start = DriveState.Point23;}

                if(waitTimer.seconds() > 0.5 && Math.abs(XDiff()) < XThreshold && Math.abs(YDiff()) < YThreshold && Math.abs(headingError()) < HeadingThreshold){
                    waitTimer.reset();
                    start = DriveState.Point23;}
                break;

            case Point23:
                speed = 1;

                YTarget = 5;
                XTarget = 3;
                headingTarget = -0.435;

                if(spindexerPos == spindexerIntake3){
                    if((centerAlpha > 0.2 && waitTimer.seconds() > 0.25) || (waitTimer.seconds() > 0.5)){
                        waitTimer.reset();
                        spindexerPos = spindexerIntake2;}}
                if(spindexerPos == spindexerIntake2){
                    if((centerAlpha > 0.2 && waitTimer.seconds() > 0.25) || (waitTimer.seconds() > 0.5)){
                        waitTimer.reset();
                        spindexerPos = spindexerIntake1;}}
                if(spindexerPos == spindexerIntake1){
                    if(centerAlpha > 0.2 && waitTimer.seconds() > 0.25){
                        bottomGatePos = bottomGateClosed;
                        intake.setPower(-1);}}

                if(waitTimer.seconds() > 2){
                    sorter = new CoolSorter(centerGreen, leftGreen, rightGreen, targetMotif);

                    if(spindexerPos == spindexerIntake1){
                        spindexerCurrentPos = 1;}
                    if(spindexerPos == spindexerIntake2){
                        spindexerCurrentPos = 2;}
                    if(spindexerPos == spindexerIntake3){
                        spindexerCurrentPos = 3;}

                    spindexerPos = spindexerOutake3;
                    waitTimer.reset();
                    start = DriveState.Point24;}

                shooterState = ShooterState.shooting;

                if(Math.abs(XDiff()) < XThreshold && Math.abs(YDiff()) < YThreshold && Math.abs(headingError()) < HeadingThreshold){
                    sorter = new CoolSorter(centerGreen, leftGreen, rightGreen, targetMotif);

                    if(spindexerPos == spindexerIntake1){
                        spindexerCurrentPos = 1;}
                    if(spindexerPos == spindexerIntake2){
                        spindexerCurrentPos = 2;}
                    if(spindexerPos == spindexerIntake3){
                        spindexerCurrentPos = 3;}

                    spindexerPos = spindexerOutake3;
                    waitTimer.reset();
                    start = DriveState.Point24;}
                break;

            case Point24:
                if(spindexerCurrentPos == 1){
                    if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                        pushArmPos = pushArmOut;
                        waitTimer.reset();
                        start = DriveState.Point25;}}

                if(spindexerCurrentPos == 2){
                    if(waitTimer.seconds() > 0.3 && currentVelocity > targetVelocity){
                        pushArmPos = pushArmOut;
                        waitTimer.reset();
                        start = DriveState.Point25;}}

                if(spindexerCurrentPos == 3){
                    if(waitTimer.seconds() > 0.5 && currentVelocity > targetVelocity){
                        pushArmPos = pushArmOut;
                        waitTimer.reset();
                        start = DriveState.Point25;}}
                break;

            case Point25:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point26;}
                break;

            case Point26:
                if(waitTimer.seconds() > 0.1){
                    spindexerPos = spindexerOutake2;
                    waitTimer.reset();
                    start = DriveState.Point27;}
                break;

            case Point27:
                if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                    pushArmPos = pushArmOut;
                    waitTimer.reset();
                    start = DriveState.Point28;}
                break;

            case Point28:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    start = DriveState.Point29;}
                break;

            case Point29:
                if(waitTimer.seconds() > 0.1){
                    spindexerPos = spindexerOutake1;
                    waitTimer.reset();
                    start = DriveState.Point30;}
                break;

            case Point30:
                if(waitTimer.seconds() > 0.2 && currentVelocity > targetVelocity){
                    pushArmPos = pushArmOut;
                    waitTimer.reset();
                    start = DriveState.Point31;}
                break;

            case Point31:
                if(waitTimer.seconds() > 0.1){
                    pushArmPos = pushArmIn;
                    waitTimer.reset();
                    if(matchTimer.seconds() < 24){
                        pushArmPos = pushArmIn;
                        waitTimer.reset();
                        start = DriveState.Point21;}

                    if(matchTimer.seconds() > 24){
                        pushArmPos = pushArmIn;
                        waitTimer.reset();
                        start = DriveState.Point43;}}
                break;

            case Point43:

                YTarget = 10;
                XTarget = 20;
                headingTarget = -Math.PI / 2;

                spindexerPos = spindexerIntake1;
                pushArmPos = pushArmIn;
                limelightMountPos = 0.4;
                break;
        }

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("headingCurrent", headingCurrent);
        packet.put("headingTarget", headingTarget);
        packet.put("YCurrent", YCurrent);
        packet.put("YTarget", YTarget);
        packet.put("XCurrent", XCurrent);
        packet.put("XTarget", XTarget);

        packet.put("Current Velocity", currentVelocity);
        packet.put("Target Velocity", targetVelocity);

        telemetry.addData("XCurrent", XCurrent);
        telemetry.addData("YCurrent", YCurrent);
        telemetry.addData("headingCurrent", headingCurrent);

        telemetry.addData("XLastError", lastErrorX);
        telemetry.addData("YLastError", lastErrorY);
        telemetry.addData("HeadingLastError", lastErrorHeading);

        telemetry.addData("Current Velocity", currentVelocity);

        telemetry.addData("XTarget", XTarget);
        telemetry.addData("YTarget", YTarget);
        telemetry.addData("headingTarget", headingTarget);
        telemetry.addData("waitTimer", waitTimer.seconds());

        telemetry.addData("centerGreen", centerGreen);
        telemetry.addData("leftGreen", leftGreen);
        telemetry.addData("rightGreen", rightGreen);
        telemetry.addData("targetMotif", targetMotif);

        telemetry.addData("state", start);

        Dashboard.sendTelemetryPacket(packet);
        Dashboard.getTelemetry().update();
    }
    public static double Headingkp() {
        return Headingkp;}
    public static double Headingki() {
        return Headingki;}
    public static double Headingkd() {
        return Headingkd;}
    public static double Ykp() {
        return Ykp;}
    public static double Ykd(){
        return Ykd;}
    public static double Xkp() {
        return Xkp;}
    public static double Xkd(){
        return Xkd;}

    public void stop(){
        //Save position here if need be
    }
}
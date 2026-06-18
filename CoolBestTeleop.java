package org.firstinspires.ftc.teamcode;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp(name = "BestTeleop", group = "AutoCorrection")
public class CoolBestTeleop extends OpMode {
    CoolNormalization Normalization;
    CoolDriveTeleop Drive;
    CoolColorSensor ColorSensor;
    CoolLimelight Limelight;
    CoolSorterTeleop Sorter;
    FtcDashboard Dashboard;
    DcMotorEx driveFR;
    DcMotorEx driveFL;
    DcMotorEx driveBR;
    DcMotorEx driveBL;
    DcMotorEx intake;
    DcMotorEx flywheel;
    Servo spindexer;
    Servo bottomGate;
    Servo topGate;
    Servo pushArm;
    Servo limelightMount;
    Servo adjustableRamp;
    GoBildaPinpointDriver odo;
    Vector2d gamepadVector;
    Vector2d gamepadRotatedVector;
    double centerAlpha;
    double gamepadLX = 0;
    double gamepadLY = 0;
    double gamepadRX = 0;
    double headingCurrent;
    double currentHeading;
    double XCorrection = 0;
    double YCorrection = 0;
    double HeadingCorrection = 0;
    double denominator = 1;
    double driveFr = 0;
    double driveBr = 0;
    double driveFl = 0;
    double driveBl = 0;
    double XTarget = 0;
    double YTarget = 0;
    double HeadingTarget = 0;
    double XCurrent = 0;
    double YCurrent = 0;
    double shooterCorrection;
    double shooterEncoder;
    double lastShooterEncoder;
    double currentVelocity;
    double velocityError;
    double hError;
    double Hintegral;
    double Hderivative;
    double lastErrorH;
    double firstBallColor;
    double secondBallColor;
    double thirdBallColor;
    public static double limelightMountPos;
    public static double Hkp = 0.01;
    public static double Hki = 0.01;
    public static double Hkd = 0.001;
    public static double targetVelocity;
    public static double spindexerPos;
    public static double pushArmPos;
    public static double adjustableRampPos;
    public static double bottomGatePos;
    public static double spindexerOutake3 = 0.81;
    public static double spindexerOutake2 = 0.5;
    public static double spindexerOutake1 = 0.2;
    public static double spindexerIntake3 = 0.35;
    public static double spindexerIntake2 = 0.67;
    public static double spindexerIntake1 = 0.965;
    public static double pushArmIn = 0.3825;
    public static double pushArmOut = 0.215;
    ElapsedTime timer = new ElapsedTime();
    ElapsedTime waitTimer = new ElapsedTime();
    ElapsedTime matchTimer = new ElapsedTime();
    int limelightPipeline;
    public enum DriveState{
        manual, lockOn}
    DriveState driveState;

    public enum Intake{
        intakeOff, intakeOn, intakeReject}
    Intake intakeState;

    public enum shooter{
        notShooting, autoIntake1, autoIntake2, autoIntake3, autoIntake4, shooting, autoShoot1, autoShoot2, autoShoot3, autoShoot4, autoShoot5, autoShoot6, autoShoot7, autoShoot8, autoShoot9, autoShoot10, autoShort1, autoShort2, autoShort3, autoShort4, autoShort5, autoShort6, autoShort7, autoShort8, autoShort9, autoShort10
    }
    shooter shooterState;
    public enum limelightCorrection{
        autoCorrection, regularCorrection
    }
    limelightCorrection LimelightCorrection;

    public enum ShotDistance{
        superCloseShot, closeShot, midShot, farShot}
    ShotDistance shotDistance;

    public enum LockOnState{
        autoLockOn, dontLockOn}
    LockOnState lockOnState;

    public enum FarShotState{
        weak, strong, veryStrong}
    FarShotState farShotState;

    public enum ColorSensorState{
        colorSensor1, colorSensor2
    }

    ColorSensorState colorSensorState;

    public enum SortShootState{
        sorting, notSorting
    }
    SortShootState sortShootState;
    double velocityDerivative;
    double velocityIntegral;
    double lastVelocityError;
    public static double shooterKd = 0; //0.00017;
    public static double shooterKi = 0; //0.000005;
    public static double shooterKf = 0.75;
    public static double shooterKp = 0.005;
    public static double Ykp = 0.1;
    public static double Ykd = 0.02;

    public static double Xkp = 0.5;
    public static double Xkd = 0.02;
    public static double Headingkp = 1.5; //2;
    public static double Headingki = 0;
    public static double Headingkd = 0.12;

    double lastErrorX;
    double lastErrorY;
    double headingLastError;
    double extraPower;

    double targetMotif;
    double headingError;
    double Headingintegral;
    double lastErrorHeading;
    double Headingderivative;


    double speed = 1; //Don't set to more than 1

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


        driveFL.setDirection(DcMotorSimple.Direction.REVERSE);
        driveBL.setDirection(DcMotorSimple.Direction.REVERSE);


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

        driveState = DriveState.manual;
        intakeState = Intake.intakeOff;
        shooterState = shooter.notShooting;

        spindexerPos = spindexerIntake1;
        spindexer.setPosition(spindexerPos);

        pushArmPos = pushArmIn;
        pushArm.setPosition(pushArmPos);

        adjustableRampPos = 0.65;
        adjustableRamp.setPosition(adjustableRampPos);


        bottomGatePos = 0.43;
        bottomGate.setPosition(bottomGatePos);

        limelightMountPos = 0.4;
        limelightMount.setPosition(limelightMountPos);

        LimelightCorrection = limelightCorrection.regularCorrection;

        shotDistance = ShotDistance.farShot;

        limelightPipeline = 1;

        lockOnState = LockOnState.dontLockOn;
        farShotState = FarShotState.weak;

        colorSensorState = ColorSensorState.colorSensor1;

        sortShootState = SortShootState.notSorting;

        targetMotif = 1;
    }
    public void start(){
        timer.reset();
        matchTimer.reset();}
    public void loop(){
        if(matchTimer.seconds() > 30 && matchTimer.seconds() < 31){
            gamepad1.rumble(250);
            gamepad2.rumble(250);}
        if(matchTimer.seconds() > 60 && matchTimer.seconds() < 61){
            gamepad1.rumble(250);
            gamepad2.rumble(250);}
        if(matchTimer.seconds() > 100 && matchTimer.seconds() < 101){
            gamepad1.rumble(250);
            gamepad2.rumble(250);}

        Sorter = new CoolSorterTeleop(firstBallColor, secondBallColor, thirdBallColor, targetMotif);

        if(matchTimer.seconds() > 120){
            gamepad1.setLedColor(255, 255, 0, 250);
            gamepad2.setLedColor(255, 255, 0, 250);}

        odo.update();

        YCurrent = odo.getPosX() / 25.4;
        XCurrent = -odo.getPosY() / 25.4;

        headingCurrent = odo.getHeading();
        if (headingCurrent > Math.PI) {
            headingCurrent -= Math.PI * 2;
        } else if (headingCurrent < -Math.PI) {
            headingCurrent += Math.PI * 2;}
        currentHeading = headingCurrent * (180 / Math.PI);

        gamepadLX = -gamepad1.left_stick_x;
        gamepadLY = gamepad1.left_stick_y;
        gamepadRX = gamepad1.right_stick_x;

        if(gamepadLX > 0.85){
            gamepadLX = 1;}
        if(gamepadLX < -0.85){
            gamepadLX = -1;}

        if(gamepadLY > 0.85){
            gamepadLY = 1;}
        if(gamepadLY < -0.85){
            gamepadLY = -1;}

        if(gamepadRX > 0.85){
            gamepadRX = 1;}
        if(gamepadRX < -0.85){
            gamepadRX= -1;}

        gamepadVector = new Vector2d(gamepadLX, gamepadLY);
        gamepadRotatedVector = gamepadVector.rotateBy(-currentHeading);

        XCorrection = gamepadRotatedVector.getX();
        YCorrection = gamepadRotatedVector.getY();

        Limelight = new CoolLimelight(hardwareMap, currentHeading, limelightPipeline);


        switch(LimelightCorrection){
            case regularCorrection:
                HeadingCorrection = gamepadRX;
                break;

            case autoCorrection:
                if(gamepadRX != 0){
                    HeadingCorrection = gamepadRX;}

                else{
                    if(Limelight.getLimelightStatus() == 1){
                        if(limelightPipeline == 1){
                            if(shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot || shotDistance == ShotDistance.superCloseShot){
                                hError = Limelight.getTx() - 9;} //Change limelight angle for close blue here, positive is clockwise, negative is counterclockwise
                            if(shotDistance == ShotDistance.farShot){
                                if(farShotState == FarShotState.weak){
                                    hError = Limelight.getTx() - 7;}
                                if(farShotState == FarShotState.veryStrong){
                                    hError = Limelight.getTx() - 6;}
                            }
                        } //Change limelight angle for far blue here, positive is clockwise, negative is counterclockwise

                        if(limelightPipeline == 0){
                            if(shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot || shotDistance == ShotDistance.superCloseShot){
                                hError = Limelight.getTx() - 7;} //Change limelight angle for close red here, positive is clockwise, negative is counterclockwise
                            if(shotDistance == ShotDistance.farShot){
                                if(farShotState == FarShotState.weak){
                                    hError = Limelight.getTx() - 2;}
                                if(farShotState == FarShotState.veryStrong){
                                    hError = Limelight.getTx() - 2;}
                            }
                        } //Change limelight angle for far red here, positive is clockwise, negative is counterclockwise
                    }

                    if(Limelight.getLimelightStatus() == 0){
                        hError = 0;}

                    headingError = HeadingTarget - headingCurrent;
                    if(shotDistance == ShotDistance.farShot && Math.abs(headingError) > 0.5){

                        Normalization = new CoolNormalization(headingError);
                        headingError = Normalization.getHeading();

                        Headingintegral = lastErrorHeading + headingError;
                        Headingderivative = (headingError - lastErrorHeading) / timer.seconds();
                        HeadingCorrection = -((headingError * Headingkp) + (Headingintegral * Headingki) + (Headingderivative * Headingkd));
                        lastErrorHeading = headingError;}

                    if(shotDistance == ShotDistance.farShot && Math.abs(headingError) < 0.5){
                        Hintegral = lastErrorH + hError;
                        Hderivative = (hError - lastErrorH) / timer.seconds();
                        HeadingCorrection = (hError * Hkp) + (Hintegral * Hki) + (Hderivative * Hkd);
                        lastErrorH = hError;}

                    if(shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot || shotDistance == ShotDistance.superCloseShot){
                        Hintegral = lastErrorH + hError;
                        Hderivative = (hError - lastErrorH) / timer.seconds();
                        HeadingCorrection = (hError * Hkp) + (Hintegral * Hki) + (Hderivative * Hkd);
                        lastErrorH = hError;}
                }
                break;
        }

        switch(lockOnState){
            case dontLockOn:
                if(gamepad1.dpadUpWasPressed()){

                    lockOnState = LockOnState.autoLockOn;}
            break;

            case autoLockOn:
                if(gamepad1.dpadUpWasPressed()){
                    lockOnState = LockOnState.dontLockOn;}
            break;

        }

        switch(driveState){
            case manual:
                shooterCorrection = 0;
                break;

            case lockOn:
                if(lockOnState == LockOnState.autoLockOn){
                    if(Math.abs(XTarget - XCurrent) > 2){
                        Xkp = 0.5; //0.5;
                    }

                    if(Math.abs(YTarget - YCurrent) > 2){
                        Ykp = 0.1; //0.1;
                    }

                    Drive = new CoolDriveTeleop(XTarget,YTarget, HeadingTarget, XCurrent, YCurrent, currentHeading, headingCurrent, lastErrorX, lastErrorY, headingLastError, timer.seconds(), Xkp, Xkd, Ykp, Ykd, Headingkp, Headingki, Headingkd);
                    YCorrection = -Drive.getYCorrection();
                    XCorrection = -Drive.getXCorrection();

                    headingError = HeadingTarget - headingCurrent;
                    Normalization = new CoolNormalization(headingError);
                    headingError = Normalization.getHeading();

                    Headingintegral = lastErrorHeading + headingError;
                    Headingderivative = (headingError - lastErrorHeading) / timer.seconds();
                    HeadingCorrection = -((headingError * Headingkp) + (Headingintegral * Headingki) + (Headingderivative * Headingkd));
                    lastErrorHeading = headingError;


                    lastErrorX = Drive.getlastErrorX();
                    lastErrorY = Drive.getlastErrorY();
                    headingLastError = Drive.getlastErrorHeading();}

                if(lockOnState == LockOnState.dontLockOn){
                    shooterCorrection = 0;
                }
            break;
        }


        denominator = Math.max(Math.abs(YCorrection) + Math.abs(XCorrection) + Math.abs(HeadingCorrection), 1);

        driveFr = ((YCorrection - XCorrection + HeadingCorrection) / denominator);
        driveBr = ((YCorrection + XCorrection + HeadingCorrection) / denominator);
        driveFl = ((YCorrection + XCorrection - HeadingCorrection) / denominator);
        driveBl = ((YCorrection - XCorrection - HeadingCorrection) / denominator);

        switch (intakeState){
            case intakeOff:
                intake.setPower(0);
                bottomGatePos = 0.43;
                break;

            case intakeOn:
                intake.setPower(1);
                bottomGatePos = 0.58;
                break;

            case intakeReject:
                intake.setPower(-1);
                bottomGatePos = 0.43;
                break;}

        ColorSensor = new CoolColorSensor(hardwareMap);

        switch(colorSensorState){
            case colorSensor1:
                centerAlpha = ColorSensor.getCenterAlpha();

                if(gamepad2.leftStickButtonWasPressed()){
                    colorSensorState = ColorSensorState.colorSensor2;}
            break;

            case colorSensor2:
                centerAlpha = ColorSensor.getCenterAlpha2();

                if(gamepad2.leftStickButtonWasPressed()){
                    colorSensorState = ColorSensorState.colorSensor1;}
            break;
        }

        if(gamepad2.right_stick_button){
            centerAlpha = 1;}

        switch(shooterState){
            case notShooting:
                flywheel.setPower(0);

                intakeState = Intake.intakeOff;
                if(gamepad1.a){
                    spindexerPos =  spindexerOutake3;} //0.28;} if something goes wrong
                if(gamepad1.b){
                    spindexerPos =  spindexerOutake2;} //0.585;} if something goes wrong
                if(gamepad1.y){
                    spindexerPos =  spindexerOutake1;} //0.89;} if something goes wrong
                break;

            case autoIntake1:
                driveState = DriveState.manual;
                extraPower = 0;

                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                if(!gamepad1.dpad_down && !gamepad1.dpad_right && !gamepad1.dpad_up){
                    intakeState = Intake.intakeOn;

                    if(centerAlpha > 0.2){
                        if(waitTimer.seconds() < 0.25){
                            firstBallColor = ColorSensor.getCenterGreen();}
                        spindexerPos = spindexerIntake2;}
                    if(spindexerPos == spindexerIntake1){
                        waitTimer.reset();}

                    if(waitTimer.seconds() > 1){
                        shooterState = shooter.autoIntake2;}}
                break;

            case autoIntake2:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;



                if(!gamepad1.dpad_down && !gamepad1.dpad_right && !gamepad1.dpad_up){
                    if(centerAlpha > 0.2){
                        if(waitTimer.seconds() < 0.25){
                            secondBallColor = ColorSensor.getCenterGreen();}
                        spindexerPos = spindexerIntake3;}
                    if(spindexerPos == spindexerIntake2){
                        waitTimer.reset();}

                    if(waitTimer.seconds() > 1){
                        shooterState = shooter.autoIntake3;}}
                break;

            case autoIntake3:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;

                if(waitTimer.seconds() > 1.5){
                    shooterState = shooter.autoIntake4;
                    waitTimer.reset();}
                break;

            case autoIntake4:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;

                if(centerAlpha > 0.2){
                    if(waitTimer.seconds() < 0.25){
                        thirdBallColor = ColorSensor.getCenterGreen();}
                    if(waitTimer.seconds() > 0.5){
                        intakeState = Intake.intakeOff;}
                }
                if(centerAlpha < 0.2){
                    waitTimer.reset();}

                if(intakeState == Intake.intakeOff){
                    waitTimer.reset();
                    shooterState = shooter.shooting;
                }
                break;

            case shooting:
                if(!gamepad1.left_stick_button && waitTimer.seconds() < 4){
                    intakeState = Intake.intakeReject;}

                if(!gamepad1.left_stick_button && waitTimer.seconds() > 4){
                    intakeState = Intake.intakeOff;}

                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;

                if(gamepad1.a){
                    spindexerPos = spindexerOutake3;} //0.74;} if something goes wrong
                if(gamepad1.b){
                    spindexerPos = spindexerOutake2;} //0.43;} if something goes wrong
                if(gamepad1.y){
                    spindexerPos = spindexerOutake1;} //0.12;} if something goes wrong
                break;

            case autoShoot1:
                driveState = DriveState.lockOn;

                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                intakeState = Intake.intakeOff;

                spindexerPos = spindexerOutake1;
                waitTimer.reset();
                shooterState = shooter.autoShoot2;
                break;

            case autoShoot2:

                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;

                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.1){
                        pushArmPos = pushArmOut;
                        shooterState = shooter.autoShoot3;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 0.1){
                        pushArmPos = pushArmOut;
                        shooterState = shooter.autoShoot3;}}
                break;

            case autoShoot3:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;

                extraPower = 10000; //0.3; Change it back to this if it is too powerful

                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.15){
                        pushArmPos = pushArmIn;
                        shooterState = shooter.autoShoot4;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 0.2){
                        pushArmPos = pushArmIn;
                        shooterState = shooter.autoShoot4;}}
                break;

            case autoShoot4:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.2){
                        spindexerPos = spindexerOutake2;
                        shooterState = shooter.autoShoot5;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 0.3){
                        spindexerPos = spindexerOutake2;
                        extraPower = 1;
                        shooterState = shooter.autoShoot5;}}
                break;

            case autoShoot5:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.4){
                        pushArmPos = pushArmOut;
                        shooterState = shooter.autoShoot6;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 0.5){
                        pushArmPos = pushArmOut;
                        shooterState = shooter.autoShoot6;}}
                break;

            case autoShoot6:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.45){
                        pushArmPos = pushArmIn;
                        shooterState = shooter.autoShoot7;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 0.6){
                        pushArmPos = pushArmIn;
                        shooterState = shooter.autoShoot7;}}
                break;

            case autoShoot7:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.5){
                        spindexerPos = spindexerOutake3;
                        shooterState = shooter.autoShoot8;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 0.7){
                        spindexerPos = spindexerOutake3;
                        extraPower = 10000;
                        shooterState = shooter.autoShoot8;}}
                break;

            case autoShoot8:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.7){
                        pushArmPos = pushArmOut;
                        shooterState = shooter.autoShoot9;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 0.9){
                        pushArmPos = pushArmOut;
                        shooterState = shooter.autoShoot9;}}
                break;

            case autoShoot9:
                shooterEncoder = flywheel.getCurrentPosition();
                currentVelocity = (shooterEncoder - lastShooterEncoder) / timer.seconds();
                velocityError = targetVelocity - currentVelocity;
                velocityDerivative = (velocityError - lastVelocityError) / timer.seconds();
                velocityIntegral = velocityError + lastVelocityError;
                flywheel.setPower(shooterKf + (velocityError * shooterKp) + (velocityDerivative * shooterKd) + (velocityIntegral * shooterKi) + extraPower);
                lastShooterEncoder = shooterEncoder;
                lastVelocityError = velocityError;


                if(shotDistance == ShotDistance.superCloseShot || shotDistance == ShotDistance.closeShot || shotDistance == ShotDistance.midShot){
                    if(waitTimer.seconds() > 0.8){
                        pushArmPos = pushArmIn;
                        shooterState = shooter.autoShoot10;}}

                if(shotDistance == ShotDistance.farShot){
                    if(waitTimer.seconds() > 1){
                        pushArmPos = pushArmIn;
                        shooterState = shooter.autoShoot10;}}
                break;

            case autoShoot10:
                extraPower = 0;
                spindexerPos = spindexerIntake1;
                driveState = DriveState.manual;
                shooterState = shooter.autoIntake1;
            break;

        }


        timer.reset();

        switch(farShotState){
            case weak:
                if(shotDistance == ShotDistance.farShot){

                    if(limelightPipeline == 1){
                        HeadingTarget = -1.15;}
                    if(limelightPipeline == 0){
                        HeadingTarget = 1.15;}

                    targetVelocity = 1350;
                    adjustableRampPos = 0.65;}
            break;

            case strong:
                if(shotDistance == ShotDistance.farShot){
                    targetVelocity = 1400;
                    adjustableRampPos = 0.65;}
            break;

            case veryStrong:
                if(shotDistance == ShotDistance.farShot){

                    if(limelightPipeline == 1){
                        HeadingTarget = -1.05;}
                    if(limelightPipeline == 0){
                        HeadingTarget = 1.05;}

                    targetVelocity = 1460;
                    adjustableRampPos = 0.65;}
            break;
        }

        if(gamepad2.a){
            targetMotif = 1;}
        if(gamepad2.b){
            targetMotif = 2;}
        if(gamepad2.y){
            targetMotif = 3;}

        if(shotDistance == ShotDistance.superCloseShot){
            targetVelocity = 775;
            adjustableRampPos = 0.55;}
        if(shotDistance == ShotDistance.closeShot){
            targetVelocity = 1015;
            adjustableRampPos = 0.65;}
        if(shotDistance == ShotDistance.midShot){
            targetVelocity = 1050;
            adjustableRampPos = 0.65;}

        if(gamepad1.left_stick_button){
            intakeState = Intake.intakeReject;}

        if(gamepad1.left_trigger > 0.5){
            spindexerPos = spindexerIntake1;
            LimelightCorrection = limelightCorrection.regularCorrection;
            shooterState = shooter.autoIntake1;}

        if(gamepad1.dpad_left){
            spindexerPos = spindexerIntake3;}
        if(gamepad1.dpad_down){
            spindexerPos = spindexerIntake2;}
        if(gamepad1.dpad_right){
            spindexerPos = spindexerIntake1;}

        if(gamepad1.right_stick_button){
            LimelightCorrection = limelightCorrection.autoCorrection;}

        if(gamepad1.x){
            pushArmPos = pushArmOut;}
        if(!gamepad1.x && shooterState != shooter.autoShoot1 && shooterState != shooter.autoShoot2 && shooterState != shooter.autoShoot3 && shooterState != shooter.autoShoot4 && shooterState != shooter.autoShoot5 && shooterState != shooter.autoShoot6 && shooterState != shooter.autoShoot7 && shooterState != shooter.autoShoot8 && shooterState != shooter.autoShoot9 && shooterState != shooter.autoShoot10){
            pushArmPos = pushArmIn;}

        if(gamepad2.left_bumper){
            limelightPipeline = 1;}
        if(gamepad2.right_bumper){
            limelightPipeline = 0;}
        if(gamepad1.optionsWasPressed()){
            odo.resetPosAndIMU();}

        if(gamepad2.left_trigger > 0.5){
            farShotState = FarShotState.weak;}
        if(gamepad2.right_trigger > 0.5){
            farShotState = FarShotState.veryStrong;}

        if(gamepad1.right_trigger > 0.5){
            if(lockOnState == LockOnState.autoLockOn){
                YTarget = YCurrent;
                XTarget = XCurrent;
                HeadingTarget = headingCurrent;}
            shooterState = shooter.autoShoot1;}


        if(gamepad2.dpad_down){
            shotDistance = ShotDistance.closeShot;}
        if(gamepad2.dpad_right){
            shotDistance = ShotDistance.midShot;}
        if(gamepad2.dpad_up){
            shotDistance = ShotDistance.farShot;}


        if(gamepad1.left_bumper){
            shooterState = shooter.notShooting;}

        driveFR.setPower(driveFr * speed);
        driveFL.setPower(driveFl * speed);
        driveBR.setPower(driveBr * speed);
        driveBL.setPower(driveBl * speed);

        spindexer.setPosition(spindexerPos);
        pushArm.setPosition(pushArmPos);
        adjustableRamp.setPosition(adjustableRampPos);
        bottomGate.setPosition(bottomGatePos);
        limelightMount.setPosition(limelightMountPos);


        telemetry.addData("IntakeState", intakeState);
        telemetry.addData("SpindexerPos", spindexerPos);
        telemetry.addData("ShooterState", shooterState);
        telemetry.addData("waitTimer", waitTimer.seconds());
        telemetry.addData("matchTimer", matchTimer.seconds());

        telemetry.addData("centerAlpha", ColorSensor.getCenterAlpha());
        telemetry.addData("centerAlpha2", ColorSensor.getCenterAlpha2());

        telemetry.addData("CurrentVelocity", currentVelocity);
        telemetry.addData("TargetVelocity", targetVelocity);

        telemetry.addData("LimelightPipeline", limelightPipeline);
        telemetry.addData("colorSensorState", colorSensorState);

        telemetry.addData("centerGreen", ColorSensor.getCenterGreen());
        telemetry.addData("centerGreen2", ColorSensor.getCenterGreen2());

        telemetry.addData("firstBallColor", firstBallColor);
        telemetry.addData("secondBallColor", secondBallColor);
        telemetry.addData("thirdBallColor", thirdBallColor);
        telemetry.addData("headingCurrent", headingCurrent);

        telemetry.addData("targetMotif", targetMotif);
        telemetry.addData("sortShootState", sortShootState);
        telemetry.addData("LimelightX", Limelight.getTx());

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Current Velocity", currentVelocity);
        packet.put("Target Velocity", targetVelocity);

        Dashboard.sendTelemetryPacket(packet);
        Dashboard.getTelemetry().update();

    }
}
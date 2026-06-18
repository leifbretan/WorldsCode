package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.geometry.Vector2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class CoolLimelight {
    Limelight3A Limelight; //for april tag detection, use the pipelines to filter which tags you want to track
    LLResult result1;
    double Tx;
    double Ty;
    double Ta;
    double limelightX;
    double limelightY;
    double limelightStatus;
    double RotatedLimelightX;
    double RotatedLimelightY;

    public CoolLimelight(HardwareMap hardwareMap, double currentHeading, int limelightPipeline1){
        Limelight = hardwareMap.get(Limelight3A.class, "limelight");
        Limelight.pipelineSwitch(limelightPipeline1);
        Limelight.start();
        result1 = Limelight.getLatestResult();


        if (result1.isValid() && result1 != null) {
            Tx = result1.getTx(); // How far left or right the target is (degrees)
            Ty = result1.getTy(); // How far up or down the target is (degrees)
            Ta = result1.getTa(); // How big the target looks (0%-100% of the image)
            limelightStatus = 1;
        }
        else{
            Tx = 0;
            Ty = 0;
            Ta = 0;
            limelightStatus = 0;
        }

        Vector2d LimelightVector = new Vector2d (limelightX, limelightY);
        Vector2d RotatedLimelightVector = LimelightVector.rotateBy(currentHeading);

        RotatedLimelightX = RotatedLimelightVector.getX();
        RotatedLimelightY = RotatedLimelightVector.getY();

    }
    public double getLimelightX() {
        return RotatedLimelightX;}
    public double getLimelightY() {
        return RotatedLimelightY;}
    public double getLimelightStatus() {
        return limelightStatus;}
    public double getTx(){
        return Tx;}

    public double getTy(){
        return Ty;}
}
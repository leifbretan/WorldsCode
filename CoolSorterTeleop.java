package org.firstinspires.ftc.teamcode;

public class CoolSorterTeleop {
    double firstPos = 0.2;
    double secondPos = 0.5;
    double thirdPos = 0.81;
    double firstPosDiff = 1;
    double secondPosDiff = 1;

    double spindexerOutake3 = 0.2;
    double spindexerOutake2 = 0.5;
    double spindexerOutake1 = 0.81;
    public CoolSorterTeleop(double firstBallColor, double secondBallColor, double thirdBallColor, double targetMotif){

        if(targetMotif == 1){

            if(thirdBallColor < firstBallColor && thirdBallColor < secondBallColor){
                firstPos = spindexerOutake1;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 1;}

            if(secondBallColor < thirdBallColor && secondBallColor < firstBallColor){
                firstPos = spindexerOutake3;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake1;

                firstPosDiff = 1;
                secondPosDiff = 1;}

            if(firstBallColor < thirdBallColor && firstBallColor < secondBallColor){
                firstPos = spindexerOutake2;
                secondPos = spindexerOutake1;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 2;}
            }

        if(targetMotif == 2){

            if(thirdBallColor < firstBallColor && thirdBallColor < secondBallColor){
                firstPos = spindexerOutake2;
                secondPos = spindexerOutake1;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 2;}

            if(secondBallColor < thirdBallColor && secondBallColor < firstBallColor){
                firstPos = spindexerOutake2;
                secondPos = spindexerOutake3;
                thirdPos = spindexerOutake1;

                firstPosDiff = 1;
                secondPosDiff = 2;}

            if(firstBallColor < thirdBallColor && firstBallColor < secondBallColor){
                firstPos = spindexerOutake1;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 1;}
        }
        if(targetMotif == 3){

            if(thirdBallColor < firstBallColor && thirdBallColor < secondBallColor){
                firstPos = spindexerOutake2;
                secondPos = spindexerOutake3;
                thirdPos = spindexerOutake1;

                firstPosDiff = 1;
                secondPosDiff = 2;}

            if(secondBallColor < thirdBallColor && secondBallColor < firstBallColor){
                firstPos = spindexerOutake1;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 1;}

            if(firstBallColor < thirdBallColor && firstBallColor < secondBallColor){
                firstPos = spindexerOutake3;
                secondPos = spindexerOutake1;
                thirdPos = spindexerOutake2;

                firstPosDiff = 2;
                secondPosDiff = 1;}
        }
    }

    public double getFirstPos(){
        return firstPos;}
    public double getSecondPos(){
        return secondPos;}
    public double getThirdPos(){
        return thirdPos;}
    public double getFirstPosDiff(){
        return firstPosDiff;}
    public double getSecondPosDiff(){
        return secondPosDiff;}
}
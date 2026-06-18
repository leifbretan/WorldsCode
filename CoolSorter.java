package org.firstinspires.ftc.teamcode;

public class CoolSorter {
    double firstPos;
    double secondPos;
    double thirdPos;
    double firstPosDiff;
    double secondPosDiff;
    public static double spindexerOutake1 = 0.81;
    public static double spindexerOutake2 = 0.5;
    public static double spindexerOutake3 = 0.2;
    double firstNoncolorPos;
    double secondNoncolorPos;
    double thirdNoncolorPos;
    double fourthNoncolorPos;
    double fifthNoncolorPos;
    double sixthNoncolorPos;
    double seventhNoncolorPos;
    double eighthNoncolorPos;
    double ninthNoncolorPos;
    double firstNoncolorPosDiff;
    double secondNoncolorPosDiff;
    double thirdNoncolorPosDiff;
    double fourthNoncolorPosDiff;
    double fifthNoncolorPosDiff;
    double sixthNoncolorPosDiff;
    public CoolSorter(double centerGreen, double leftGreen, double rightGreen, double targetMotif){
        rightGreen += 0.0005;

        if(targetMotif == 1){

            firstNoncolorPos = spindexerOutake1;
            secondNoncolorPos = spindexerOutake2;
            thirdNoncolorPos = spindexerOutake3;
            fourthNoncolorPos = spindexerOutake3;
            fifthNoncolorPos = spindexerOutake2;
            sixthNoncolorPos = spindexerOutake1;
            seventhNoncolorPos = spindexerOutake2;
            eighthNoncolorPos = spindexerOutake1;
            ninthNoncolorPos = spindexerOutake3;

            firstNoncolorPosDiff = 1;
            secondNoncolorPosDiff = 1;
            thirdNoncolorPosDiff = 1;
            fourthNoncolorPosDiff = 1;
            fifthNoncolorPosDiff = 1;
            sixthNoncolorPosDiff = 2;

            if(centerGreen < leftGreen && centerGreen < rightGreen){
                firstPos = spindexerOutake1;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 1;}

            if(rightGreen < centerGreen && rightGreen < leftGreen){
                firstPos = spindexerOutake3;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake1;

                firstPosDiff = 1;
                secondPosDiff = 1;}

            if((leftGreen) < centerGreen && (leftGreen) < rightGreen){
                firstPos = spindexerOutake1;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 1;}
            }

        if(targetMotif == 2){

            firstNoncolorPos = spindexerOutake2;
            secondNoncolorPos = spindexerOutake1;
            thirdNoncolorPos = spindexerOutake3;
            fourthNoncolorPos = spindexerOutake2;
            fifthNoncolorPos = spindexerOutake3;
            sixthNoncolorPos = spindexerOutake1;
            seventhNoncolorPos = spindexerOutake1;
            eighthNoncolorPos = spindexerOutake2;
            ninthNoncolorPos = spindexerOutake3;

            firstNoncolorPosDiff = 1;
            secondNoncolorPosDiff = 2;
            thirdNoncolorPosDiff = 1;
            fourthNoncolorPosDiff = 2;
            fifthNoncolorPosDiff = 1;
            sixthNoncolorPosDiff = 1;

            if(centerGreen < leftGreen && centerGreen < rightGreen){
                firstPos = spindexerOutake2;
                secondPos = spindexerOutake1;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 2;}

            if(rightGreen < centerGreen && rightGreen < leftGreen){
                firstPos = spindexerOutake2;
                secondPos = spindexerOutake3;
                thirdPos = spindexerOutake1;

                firstPosDiff = 1;
                secondPosDiff = 2;}

            if(leftGreen < centerGreen && leftGreen < rightGreen){
                firstPos = spindexerOutake1;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 1;}
        }
        if(targetMotif == 3){

            firstNoncolorPos = spindexerOutake2;
            secondNoncolorPos = spindexerOutake3;
            thirdNoncolorPos = spindexerOutake1;
            fourthNoncolorPos = spindexerOutake1;
            fifthNoncolorPos = spindexerOutake2;
            sixthNoncolorPos = spindexerOutake3;
            seventhNoncolorPos = spindexerOutake3;
            eighthNoncolorPos = spindexerOutake1;
            ninthNoncolorPos = spindexerOutake2;

            firstNoncolorPosDiff = 1;
            secondNoncolorPosDiff = 2;
            thirdNoncolorPosDiff = 1;
            fourthNoncolorPosDiff = 1;
            fifthNoncolorPosDiff = 2;
            sixthNoncolorPosDiff = 1;

            if(centerGreen < leftGreen && centerGreen < rightGreen){
                firstPos = spindexerOutake2;
                secondPos = spindexerOutake3;
                thirdPos = spindexerOutake1;

                firstPosDiff = 1;
                secondPosDiff = 2;}

            if(rightGreen < centerGreen && rightGreen < leftGreen){
                firstPos = spindexerOutake1;
                secondPos = spindexerOutake2;
                thirdPos = spindexerOutake3;

                firstPosDiff = 1;
                secondPosDiff = 1;}

            if(leftGreen < centerGreen && leftGreen < rightGreen){
                firstPos = spindexerOutake3;
                secondPos = spindexerOutake1;
                thirdPos = spindexerOutake2;

                firstPosDiff = 2;
                secondPosDiff = 1;}
        }

        if(targetMotif == 0){

            firstNoncolorPos = spindexerOutake3;
            secondNoncolorPos = spindexerOutake2;
            thirdNoncolorPos = spindexerOutake1;
            fourthNoncolorPos = spindexerOutake3;
            fifthNoncolorPos = spindexerOutake2;
            sixthNoncolorPos = spindexerOutake1;
            seventhNoncolorPos = spindexerOutake3;
            eighthNoncolorPos = spindexerOutake2;
            ninthNoncolorPos = spindexerOutake1;

            firstNoncolorPosDiff = 1;
            secondNoncolorPosDiff = 1;
            thirdNoncolorPosDiff = 1;
            fourthNoncolorPosDiff = 1;
            fifthNoncolorPosDiff = 1;
            sixthNoncolorPosDiff = 1;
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
    public double getFirstNoncolorPos(){
        return firstNoncolorPos;}
    public double getSecondNoncolorPos(){
        return secondNoncolorPos;}
    public double getThirdNoncolorPos(){
        return thirdNoncolorPos;}
    public double getFourthNoncolorPos(){
        return fourthNoncolorPos;}
    public double getFifthNoncolorPos(){
        return fifthNoncolorPos;}
    public double getSixthNoncolorPos(){
        return sixthNoncolorPos;}
    public double getSeventhNoncolorPos(){
        return seventhNoncolorPos;}
    public double getEighthNoncolorPos(){
        return eighthNoncolorPos;}
    public double getNinthNoncolorPos(){
        return ninthNoncolorPos;}
    public double getFirstNoncolorPosDiff(){
        return firstNoncolorPosDiff;}
    public double getSecondNoncolorPosDiff(){
        return secondNoncolorPosDiff;}
    public double getThirdNoncolorPosDiff(){
        return thirdNoncolorPosDiff;}
    public double getFourthNoncolorPosDiff(){
        return fourthNoncolorPosDiff;}
    public double getFifthNoncolorPosDiff(){
        return fifthNoncolorPosDiff;}
    public double getSixthNoncolorPosDiff(){
        return sixthNoncolorPosDiff;}
}
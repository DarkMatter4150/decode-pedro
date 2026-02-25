package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

public class Intake {
    private DcMotor intake;
    private CRServo leftFeeder, rightFeeder;
    public Intake(DcMotor intake, CRServo leftFeeder, CRServo rightFeeder) {
        this.intake = intake;
        this.leftFeeder = leftFeeder;
        this.rightFeeder = rightFeeder;
        //todo, ensure directions are correct
    }
    public void Collect(Gamepad gamepad2){
        if(gamepad2.left_bumper){
            intake.setPower(-1);

        }else{
            intake.setPower(0);
        }

    }
    public void Transfer(Gamepad gamepad2){

        if (gamepad2.left_bumper){

        } else if (gamepad2.right_bumper){
            leftFeeder.setPower(-1.0);
            rightFeeder.setPower(1.0);
        } else {
            leftFeeder.setPower(0.0);
            rightFeeder.setPower(0.0);
        }
    }
}

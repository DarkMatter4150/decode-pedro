package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Shooter {

    public final DcMotorEx shooter;
    public final DcMotorEx shooter2;
    public final DcMotorEx hoodMotor;
    public final DcMotorEx flMotor;
    public final DcMotorEx brMotor;

    private PID hPID = new PID(0.002, 0, 0.0001);
    private PID vPID = new PID(0, 0, 0);

    public double p = 0;
    public double i = 0;
    public double d = 0;
    public double feedforward = 0;

    public double vP = 0;
    public double vI = 0;
    public double vD = 0;
    public double vFeedforward = 0;

    private double targetHoodPosition = 0;
    private double targetVelocity = 0;

    // Preset positions array
    private double[] presetPositions = {0, 1000, 2000, 2500};

    public Shooter(DcMotorEx shooterMotor, DcMotorEx shooterMotor2, DcMotorEx hoodMotor, DcMotorEx flMotor, DcMotorEx br) {
        this.shooter = shooterMotor;
        this.shooter2 = shooterMotor2;
        this.hoodMotor = hoodMotor;
        this.flMotor = flMotor;
        this.brMotor = br;
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        hoodMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        hoodMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        flMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    public void setPos(int index) {
        if (index >= 0 && index < presetPositions.length) {
            targetHoodPosition = presetPositions[index];
        }
    }

    public void setTargetHoodPosition(double target) {
        targetHoodPosition = target;
    }

    public void setTargetVelocity(double target) {
        targetVelocity = target;
    }

    public double getTargetHoodPosition() {
        return targetHoodPosition;
    }

    public double getHoodPosition() {
        return flMotor.getCurrentPosition();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getVelocity() {
        // (ticks per second)
        return brMotor.getVelocity();
    }

    public void updateHood() {
        hPID.setPID(p, i, d);
        double pidPower = hPID.Calculate(targetHoodPosition, flMotor.getCurrentPosition());
        double totalPower = pidPower + feedforward;
        totalPower = Math.max(-1, Math.min(1, totalPower));
        hoodMotor.setPower(totalPower);
    }

    public void updateVelocity() {
        vPID.setPID(vP, vI, vD);
        double currentVelocity = getVelocity();
        double pidPower = vPID.Calculate(targetVelocity, currentVelocity);
        double totalPower = pidPower + vFeedforward;
        totalPower = Math.max(-1, Math.min(1, totalPower));
        shooter.setPower(totalPower);
        shooter2.setPower(totalPower);
    }

    public void stopShooter() {
        shooter.setPower(0);
        shooter2.setPower(0);
    }

    public void setShooterPower(double p){
        shooter.setPower(-p);
        shooter2.setPower(-p);
    }
}
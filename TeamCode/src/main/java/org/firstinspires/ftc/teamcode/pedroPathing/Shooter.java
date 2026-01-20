package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

public class Shooter {

    public final DcMotorEx shooter;
    public final DcMotorEx hoodMotor;
    public final DcMotorEx flMotor;

    private final FtcDashboard dashboard = FtcDashboard.getInstance();
    private PID hPID = new PID(0, 0, 0);
    private PID shooterVelocityPID = new PID(0, 0, 0);

    public double p = 0.005;
    public double i = 0;
    public double d = 0.1;
    public double feedforward = 0.0;
    private double targetHoodPosition = 0;

    public double shooterP = 0;
    public double shooterI = 0;
    public double shooterD = 0;
    public double shooterFeedforward = 0.0;
    private double targetShooterVelocity = 0;

    public Shooter(DcMotorEx shooterMotor, DcMotorEx hoodMotor, DcMotorEx flMotor) {
        this.shooter = shooterMotor;
        this.hoodMotor = hoodMotor;
        this.flMotor = flMotor;
        this.shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        this.flMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        this.hoodMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void updateHood() {
        hPID.setPID(p, i, d);
        double pidPower = hPID.Calculate(targetHoodPosition, flMotor.getCurrentPosition());
        double totalPower = pidPower + feedforward;
        totalPower = Math.max(-1, Math.min(1, totalPower));
        hoodMotor.setPower(totalPower);
    }

    public void setTargetHoodPosition(double targetPosition) {
        this.targetHoodPosition = targetPosition;
    }

    public void updateShooterVelocity() {
        shooterVelocityPID.setPID(shooterP, shooterI, shooterD);
        double currentVelocity = shooter.getVelocity();
        double pidPower = shooterVelocityPID.Calculate(targetShooterVelocity, currentVelocity);
        double totalPower = pidPower + shooterFeedforward;
        totalPower = Math.max(-1, Math.min(1, totalPower));
        shooter.setPower(totalPower);
    }

    public void setTargetShooterVelocity(double velocity) {
        this.targetShooterVelocity = velocity;
    }

    public void setPower(double power) {
        shooter.setPower(-power);
    }

    public void sendDashboardData() {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Hood Position", flMotor.getCurrentPosition());
        packet.put("Hood Target Position", targetHoodPosition);
        packet.put("PID P", p);
        packet.put("PID I", i);
        packet.put("PID D", d);
        packet.put("Feedforward", feedforward);
        packet.put("Shooter Velocity", shooter.getVelocity());
        packet.put("Shooter Target Velocity", targetShooterVelocity);
        packet.put("Shooter PID P", shooterP);
        packet.put("Shooter PID I", shooterI);
        packet.put("Shooter PID D", shooterD);
        packet.put("Shooter Feedforward", shooterFeedforward);
        dashboard.sendTelemetryPacket(packet);
    }
}

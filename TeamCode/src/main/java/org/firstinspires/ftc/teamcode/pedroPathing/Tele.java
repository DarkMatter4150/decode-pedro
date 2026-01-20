package org.firstinspires.ftc.teamcode.pedroPathing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Config
@TeleOp
public class Tele extends OpMode {

    public Chassis chassis;
    public Shooter shooter;
    public Intake intake;

    public static double P = 0.01;
    public static double I = 0;
    public static double D = 0;

    public static double shooterP = 0.001;
    public static double shooterI = 0;
    public static double shooterD = 0;
    public static double shooterFeedforward = 0.0;
    public static double targetShooterVelocity = 0;

    private double targetHoodPosition = 0;

    private boolean dpadUpPrev = false;
    private boolean dpadDownPrev = false;

    @Override
    public void init() {
        chassis = new Chassis(
                hardwareMap.get(DcMotor.class, "fl"),
                hardwareMap.get(DcMotor.class, "fr"),
                hardwareMap.get(DcMotor.class, "bl"),
                hardwareMap.get(DcMotor.class, "br")
        );

        intake = new Intake(
                hardwareMap.get(DcMotor.class, "it"),
                hardwareMap.get(CRServo.class, "leftfeeder"),
                hardwareMap.get(CRServo.class, "rightfeeder")
        );

        shooter = new Shooter(
                hardwareMap.get(DcMotorEx.class, "sh"),
                hardwareMap.get(DcMotorEx.class, "hood"),
                hardwareMap.get(DcMotorEx.class, "fl")
        );

        shooter.flMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.hoodMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        targetHoodPosition = shooter.flMotor.getCurrentPosition();
    }

    @Override
    public void loop() {
        chassis.Drive(gamepad1);
        intake.Collect(gamepad2);
        intake.Transfer(gamepad2);

        if (gamepad2.dpad_down && !dpadDownPrev) {
            targetHoodPosition += 1;
        }
        if (gamepad2.dpad_up && !dpadUpPrev) {
            targetHoodPosition -= 1;
        }

        dpadUpPrev = gamepad2.dpad_up;
        dpadDownPrev = gamepad2.dpad_down;

        shooter.p = P;
        shooter.i = I;
        shooter.d = D;
        shooter.setTargetHoodPosition(targetHoodPosition);
        shooter.updateHood();
        /*
        shooter.shooterP = shooterP;
        shooter.shooterI = shooterI;
        shooter.shooterD = shooterD;
        shooter.shooterFeedforward = shooterFeedforward;
        shooter.setTargetShooterVelocity(targetShooterVelocity);
        shooter.updateShooterVelocity();
        */
        shooter.setPower(gamepad2.right_trigger);
        shooter.sendDashboardData();

        telemetry.addData("Hood Pos", shooter.flMotor.getCurrentPosition());
        telemetry.addData("Target Pos", targetHoodPosition);
        telemetry.addData("Shooter Velocity", shooter.shooter.getVelocity());
        telemetry.addData("Target Shooter Velocity", targetShooterVelocity);
        telemetry.update();
    }
}

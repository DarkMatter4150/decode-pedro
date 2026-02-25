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
    public static double P = 0.002;
    public static double I = 0;
    public static double D = 0.0001;
    public static double hoodTarget = 0;
    public static double hoodFF = 0;
    public static double vP = 0.002;
    public static double vI = 0;
    public static double vD = 0.0001;
    public static double targetVelocity = 0;
    public static double vFF = 0;

    private final FtcDashboard dashboard = FtcDashboard.getInstance();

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
                hardwareMap.get(DcMotorEx.class, "sh2"),
                hardwareMap.get(DcMotorEx.class, "hood"),
                hardwareMap.get(DcMotorEx.class, "fl"),
                hardwareMap.get(DcMotorEx.class, "sh")
        );


        hoodTarget = shooter.getHoodPosition();
    }

    @Override
    public void loop() {

        /*
        if (gamepad2.y) {
            shooter.setPos(0);  // Position 0
        } else if (gamepad2.x) {
            shooter.setPos(1);  // Position 1000
        } else if (gamepad2.b) {
            shooter.setPos(2);  // Position 2000
        } else if (gamepad2.a) {
            shooter.setPos(3);  // Position 3000
        }

        if (gamepad2.dpad_up) {
            hoodTarget += 10;
        } else if (gamepad2.dpad_down) {
            hoodTarget -= 10;
        }

        hoodTarget = shooter.getTargetHoodPosition();


        shooter.p = P;
        shooter.i = I;
        shooter.d = D;
        shooter.feedforward = hoodFF;
            */

        /*
        shooter.vP = vP;
        shooter.vI = vI;
        shooter.vD = vD;
        shooter.vFeedforward = vFF;
        */

        //shooter.setTargetHoodPosition(hoodTarget);
        //shooter.setTargetVelocity(targetVelocity);

        //shooter.updateHood();
        shooter.setShooterPower(Math.min(gamepad1.right_trigger * (12.0 / hardwareMap.voltageSensor.iterator().next().getVoltage()), 1.0));

        //shooter.updateVelocity();
        chassis.Drive(gamepad1);
        intake.Collect(gamepad1);
        intake.Transfer(gamepad1);

        // Send dashboard telemetry
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Hood Target", shooter.getTargetHoodPosition());
        packet.put("Hood Position", shooter.getHoodPosition());
        //packet.put("Shooter Target Velocity", shooter.getTargetVelocity());
        //packet.put("Shooter Velocity", shooter.getVelocity());
        dashboard.sendTelemetryPacket(packet);

        // Send driver station telemetry
        telemetry.addData("Hood Pos", shooter.getHoodPosition());
        telemetry.addData("Hood Target", shooter.getTargetHoodPosition());
        telemetry.addData("Shooter Power", Math.min(gamepad2.right_trigger * (12.0 / hardwareMap.voltageSensor.iterator().next().getVoltage()), 1.0));
        //telemetry.addData("Shooter Vel", shooter.getVelocity());
        //telemetry.addData("Target Vel", shooter.getTargetVelocity());
        telemetry.update();
    }
}
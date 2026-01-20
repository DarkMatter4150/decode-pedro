package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PID {

    private double Kp, Ki, Kd;
    private double integral;
    private double previousError;
    private ElapsedTime timer = new ElapsedTime();

    public PID(double Kp, double Ki, double Kd) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
    }

    public void setPID(double Kp, double Ki, double Kd) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
    }

    public double Calculate(double targetPos, double currentPos) {
        double error = targetPos - currentPos;
        double dt = timer.seconds();
        timer.reset();
        integral += error * dt;
        double derivative = (error - previousError) / dt;
        previousError = error;
        return Kp * error + Ki * integral + Kd * derivative;
    }
}

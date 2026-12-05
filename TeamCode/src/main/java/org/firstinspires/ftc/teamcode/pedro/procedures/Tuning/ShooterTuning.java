package org.firstinspires.ftc.teamcode.pedro.procedures.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;


@Config
@TeleOp(name = "Shooter PIDF 调优程序", group = "Debug")
public class ShooterTuning extends LinearOpMode {

    public static double TARGET_RPM = 0.0;
    public static double P = 0.01;
    public static double I = 0.000001;
    public static double D = 0.0000001;
    public static boolean INVERT_VELOCITY_SIGN = false;

    public static double kV = 0.00073157;
    public static double kS = 0.1972544;

    public static double MAX_BRAKE_POWER = 0;

    private DcMotorEx shooter;
    private VoltageSensor batteryVoltageSensor;
    private ElapsedTime timer = new ElapsedTime();

    private double lastError = 0;
    private double integralSum = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        telemetry.addData("Status", "等待开始...");
        telemetry.update();

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {
            double currentVelTPS = getVelocityTPS();
            double targetVelTPS = (TARGET_RPM * 28.0) / 60.0;

            double dt = timer.seconds();
            timer.reset();
            if (dt == 0) dt = 1e-9;

            double error = targetVelTPS - currentVelTPS;

            if (TARGET_RPM > 100) {
                integralSum += error * dt;
            } else {
                integralSum = 0;
            }

            double maxIntegral = 0.25;
            if (I != 0.0) {
                if (integralSum > maxIntegral / I) integralSum = maxIntegral / I;
                if (integralSum < -maxIntegral / I) integralSum = -maxIntegral / I;
            } else {
                integralSum = 0;
            }

            double derivative = (error - lastError) / dt;
            lastError = error;

            double currentVoltage = batteryVoltageSensor.getVoltage();
            double feedforward = 0.0;
            if (targetVelTPS > 0) {
                feedforward = kS * Math.signum(targetVelTPS) + kV * targetVelTPS;
            }

            double pid = (P * error) + (I * integralSum) + (D * derivative);
            double basePower = feedforward + pid;
            double power = basePower * (12.5 / currentVoltage);

            if (TARGET_RPM <= 0) {
                power = 0;
                integralSum = 0;
            }

            power = Math.max(MAX_BRAKE_POWER, Math.min(1.0, power));

            shooter.setPower(power);

            double currentRPM = (currentVelTPS * 60.0) / 28.0;
            telemetry.addData("0-Target RPM", TARGET_RPM);
            telemetry.addData("1-Actual RPM", currentRPM);
            telemetry.addData("2-Error RPM", TARGET_RPM - currentRPM);
            telemetry.addData("3-Motor Power", power);
            telemetry.addData("4-Integral Sum", integralSum);
            telemetry.addData("5-Current Voltage", currentVoltage);
            telemetry.update();
        }
    }

    private double getVelocityTPS() {
        double velocity = shooter.getVelocity();
        return INVERT_VELOCITY_SIGN ? -velocity : velocity;
    }
}

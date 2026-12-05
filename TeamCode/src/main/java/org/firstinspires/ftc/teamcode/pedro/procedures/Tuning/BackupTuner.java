package org.firstinspires.ftc.teamcode.pedro.procedures.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp(name = "Backup Shooter PIDF Tuner", group = "Debug")
public class BackupTuner extends LinearOpMode {

    public static double TARGET_RPM = 0.0;
    public static double kP = 0.000016;
    public static double kI = 0.0;
    public static double kD = 0.000016;
    public static double kF = 0.0004; // Multiplies target TPS.
    public static double kS = 0.0;
    public static boolean INVERT_VELOCITY_SIGN = false;

    private DcMotorEx shooter;
    private VoltageSensor batteryVoltageSensor;
    private final ElapsedTime timer = new ElapsedTime();

    private double integralSum = 0.0;
    private double lastErrorTPS = 0.0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        timer.reset();
        while (opModeIsActive()) {
            double currentVelTPS = getVelocityTPS();
            double targetVelTPS = TARGET_RPM * 28.0 / 60.0;

            double dt = timer.seconds();
            timer.reset();
            if (dt <= 0.0) dt = 1e-9;

            double errorTPS = targetVelTPS - currentVelTPS;

            if (TARGET_RPM > 0) {
                integralSum += errorTPS * dt;
            } else {
                integralSum = 0.0;
            }

            double derivative = (errorTPS - lastErrorTPS) / dt;
            lastErrorTPS = errorTPS;

            double feedforward = 0.0;
            if (targetVelTPS > 0.0) {
                feedforward = kS + (kF * targetVelTPS);
            }

            double pid = (kP * errorTPS) + (kI * integralSum) + (kD * derivative);
            double voltage = batteryVoltageSensor.getVoltage();
            if (voltage < 1.0) voltage = 12.5;

            double power = (feedforward + pid) * (12.5 / voltage);
            if (TARGET_RPM <= 0.0) {
                power = 0.0;
            }
            power = Math.max(-1.0, Math.min(1.0, power));

            shooter.setPower(power);

            double currentRPM = currentVelTPS * 60.0 / 28.0;
            telemetry.addData("Target RPM", TARGET_RPM);
            telemetry.addData("Actual RPM", currentRPM);
            telemetry.addData("Error RPM", TARGET_RPM - currentRPM);
            telemetry.addData("Power", power);
            telemetry.addData("Voltage", voltage);
            telemetry.update();
        }

        shooter.setPower(0.0);
    }

    private double getVelocityTPS() {
        double velocity = shooter.getVelocity();
        return INVERT_VELOCITY_SIGN ? -velocity : velocity;
    }
}

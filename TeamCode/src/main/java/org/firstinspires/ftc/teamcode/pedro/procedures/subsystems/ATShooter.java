package org.firstinspires.ftc.teamcode.pedro.procedures.subsystems;


import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

public class ATShooter {

    public static double SHOOT_RPM = 2700;
    public static double TICKS_PER_REV = 28.0;

    public static double FLYWHEEL_kP = 0.0;
    public static double FLYWHEEL_kI = 0.0;
    public static double FLYWHEEL_kD = 0.0;
    public static double FLYWHEEL_kF = 0.0;

    private DcMotorEx shooter;
    private VoltageSensor batteryVoltageSensor;

    private ElapsedTime timer = new ElapsedTime();
    private double lastErrorTPS = 0;
    private double integralSum = 0;

    private boolean isFlywheelReady = false;
    private double currentRPM = 0.0;
    private String activeBoost = "None";

    public ATShooter(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    public void start() {
        timer.reset();
        lastErrorTPS = 0;
        integralSum = 0;
    }

    public void update(double targetVelocityRPM, boolean isEmergencyBrake, boolean isActiveSpooling) {
        // [1] Dynamic ready tolerance (same as Shooter)
        double dynamicTolerance;
        if (targetVelocityRPM <= 2000) {
            dynamicTolerance = 250.0;
        } else if (targetVelocityRPM >= 5050.0) {
            dynamicTolerance = 120.0;
        } else {
            double ratio = (targetVelocityRPM - 2000) / (5050 - 2000);
            dynamicTolerance = 250.0 - ratio * (250.0 - 120.0);
        }

        // AutoTune measures abs(velocity); gains assume positive ticks/sec
        double currentVelTPS = Math.abs(shooter.getVelocity());
        double targetVelTPS = (targetVelocityRPM * TICKS_PER_REV) / 60.0;
        currentRPM = (currentVelTPS * 60.0) / TICKS_PER_REV;
        double errorRPM = targetVelocityRPM - currentRPM;

        // [2] Flywheel ready state machine
        if (!isActiveSpooling) {
            isFlywheelReady = false;
        } else {
            if (!isFlywheelReady) {
                if (currentRPM >= targetVelocityRPM - 80.0) {
                    isFlywheelReady = true;
                }
            } else {
                if (currentRPM < targetVelocityRPM - dynamicTolerance) {
                    isFlywheelReady = false;
                }
            }
        }

        double dt = timer.seconds();
        timer.reset();
        if (dt == 0) dt = 1e-9;

        double errorTPS = targetVelTPS - currentVelTPS;

        // [3] Integral
        if (targetVelocityRPM > 100) {
            integralSum += errorTPS * dt;
        } else {
            integralSum = 0;
        }

        double maxIntegral = 0.25;
        if (FLYWHEEL_kI != 0) {
            if (integralSum > maxIntegral / FLYWHEEL_kI) integralSum = maxIntegral / FLYWHEEL_kI;
            if (integralSum < -maxIntegral / FLYWHEEL_kI) integralSum = -maxIntegral / FLYWHEEL_kI;
        }

        // [4] Derivative
        double derivative = (errorTPS - lastErrorTPS) / dt;
        lastErrorTPS = errorTPS;

        // [5] AutoTune PIDF: kP*e + kI*i + kD*d + kF*setpoint
        double pidf = 0.0;
        if (targetVelTPS > 0) {
            pidf = (FLYWHEEL_kP * errorTPS)
                    + (FLYWHEEL_kI * integralSum)
                    + (FLYWHEEL_kD * derivative)
                    + (FLYWHEEL_kF * targetVelTPS);
        }

        double voltage = batteryVoltageSensor.getVoltage();
        if (voltage < 1.0) voltage = 12.5;
        double power = pidf * (12.5 / voltage);

        // [6] Bang-Bang boost
        double bangBangThreshold = 400.0;
        activeBoost = "None";

        if (isActiveSpooling && targetVelocityRPM > 100) {
            if (errorRPM > bangBangThreshold) {
                power = 1.0;
                integralSum = 0;
                activeBoost = "Bang-Bang (极速补电)";
            }
        }

        if (isEmergencyBrake || targetVelocityRPM <= 0) {
            power = 0;
            integralSum = 0;
        }

        power = Math.max(-1.0, Math.min(1.0, power));

        shooter.setPower(power);
    }

    public Command shoot() {
        return Command.build()
                .setStart(() -> {
                    start();
                    update(SHOOT_RPM, false, true);
                })
                .setExecute(() -> update(SHOOT_RPM, false, true))
                .setEnd(endCondition -> update(0, true, false))
                .requiring(this);
    }

    /** Manual power override (e.g. reverse unjam). Clears PID integral. */
    public void setPower(double power) {
        integralSum = 0;
        isFlywheelReady = false;
        shooter.setPower(power);
    }

    public boolean isReady() { return isFlywheelReady; }
    public double getCurrentRPM() { return currentRPM; }
    public String getActiveBoostState() { return activeBoost; }
}
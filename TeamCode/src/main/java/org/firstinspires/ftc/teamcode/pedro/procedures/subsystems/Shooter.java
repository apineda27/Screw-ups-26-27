package org.firstinspires.ftc.teamcode.pedro.procedures.subsystems;


import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {

    public static double SHOOT_RPM = 2900;
    public static double FLYWHEEL_kP = 0.0011;
    public static double FLYWHEEL_kI = 0.000001;
    public static double FLYWHEEL_kD = 0.0000012;
    public static double FLYWHEEL_kS = 0.3693;
    public static double FLYWHEEL_kV = 0.0005272;
    private DcMotorEx shooter;
    private VoltageSensor batteryVoltageSensor;

    private ElapsedTime timer = new ElapsedTime();
    private double lastErrorTPS = 0;
    private double integralSum = 0;

    private boolean isFlywheelReady = false;
    private double currentRPM = 0.0;
    private String activeBoost = "None";

    public Shooter(HardwareMap hardwareMap) {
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
        // [1] 动态容差计算 - 引用 GlobalConstants
        double dynamicTolerance;
        if (targetVelocityRPM <= 2000) {
            dynamicTolerance = 250.0;
        } else if (targetVelocityRPM >= 5050.0) {
            dynamicTolerance = 120.0;
        } else {
            double ratio = (targetVelocityRPM - 2000) / (5050 - 2000);
            dynamicTolerance = 250.0 - ratio * (250.0 - 120.0);
        }

        double currentVelTPS = -shooter.getVelocity();
        double targetVelTPS = (targetVelocityRPM * 28.0) / 60.0;
        currentRPM = (currentVelTPS * 60.0) / 28.0;
        double errorRPM = targetVelocityRPM - currentRPM;

        // [2] 飞轮就绪状态机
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

        // [3] 积分计算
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

        // [4] 微分计算
        double derivative = (errorTPS - lastErrorTPS) / dt;
        lastErrorTPS = errorTPS;

        double feedforward = 0.0;
        if (targetVelTPS > 0) {
            feedforward = FLYWHEEL_kS * Math.signum(targetVelTPS)
                    + FLYWHEEL_kV * targetVelTPS;
        }
        double pid = (FLYWHEEL_kP * errorTPS)
                + (FLYWHEEL_kI * integralSum)
                + (FLYWHEEL_kD * derivative);
        double voltage = batteryVoltageSensor.getVoltage();
        if (voltage < 1.0) voltage = 12.5;
        double power = (feedforward + pid) * (12.5 / voltage);

        // [6] Bang-Bang 补电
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

    /** Open-loop shooter at a fixed power until the command ends. */
    public Command runPower(double power) {
        return Command.build()
                .setStart(() -> setPower(power))
                .setExecute(() -> setPower(power))
                .setEnd(endCondition -> setPower(0))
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

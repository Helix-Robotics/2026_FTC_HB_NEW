package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterV4;

@TeleOp(name = "Shooter Spin Up Tuner", group = "Tuning")
public class ShooterSpinUpTuner extends OpMode {
    public static double P = ShooterV4.V4_SHOOTER_P;
    public static double D = ShooterV4.V4_SHOOTER_D;
    public static double F = ShooterV4.V4_SHOOTER_F;

    public static double target_speed = 1140;
    public static double TEST_DURATION_MS = 5000;

    private DcMotorEx shooter;
    private DcMotorEx feeder;
    private DcMotorEx intake;
    private Servo gate;

    private enum Mode { KF, KP, KD }
    private Mode mode = Mode.KF;
    private boolean running = false;
    private String status = "Ready";

    private final ElapsedTime timer = new ElapsedTime();
    private boolean measuringSpinUp = false;
    private double runTarget;
    private double runDurationMs;
    private double spinUpTimeMs = -1;
    private double highestSpeed = 0;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setDirection(Servo.Direction.REVERSE);
        stop();
        telemetry.addLine("A: Start   Y: Stop   X: Select KF, KP or KD");
        showGain();
        showGainSteps();
        telemetry.update();
    }

    @Override
    public void loop() {
        stopFeeding();
        double speed = shooter.getVelocity();

        if (gamepad1.yWasPressed()) {
            stop();
            status = "Stopped";
        }

        updateTuningControls(speed);

        if (!running && gamepad1.aWasPressed() && !gamepad1.y) {
            startTest(speed);
            if (running) {
                speed = shooter.getVelocity();
            }
        }

        if (running) {
            updateTest(speed);
        }

        showTelemetry(speed);
    }

    private void stopFeeding() {
        feeder.setPower(0);
        intake.setPower(0);
        gate.setPosition(0);
    }

    @Override
    public void stop() {
        running = false;
        measuringSpinUp = false;
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setPower(0);
        stopFeeding();
    }

    // tuning controls
    private void updateTuningControls(double speed) {
        boolean changeMode = gamepad1.xWasPressed();
        boolean increase = gamepad1.dpadUpWasPressed();
        boolean decrease = gamepad1.dpadDownWasPressed();

        if (!changeMode && !increase && !decrease) {
            return;
        }

        if (changeMode) {
            selectNextMode();
        }
        if (increase) {
            adjustGain(upStep());
        }
        if (decrease) {
            adjustGain(-downStep());
        }

        measuringSpinUp = false;
        spinUpTimeMs = -1;
        highestSpeed = speed;
        if (running) {
            applyPIDF();
            status = "Running";
        }
    }

    private void selectNextMode() {
        if (mode == Mode.KF) {
            mode = Mode.KP;
        } else if (mode == Mode.KP) {
            mode = Mode.KD;
        } else {
            mode = Mode.KF;
        }
    }

    private double upStep() {
        if (mode == Mode.KP) {
            return 1.0;
        }
        return 0.1;
    }

    private double downStep() {
        if (mode == Mode.KP) {
            return 0.5;
        }
        return 0.05;
    }

    private void adjustGain(double change) {
        if (mode == Mode.KP) {
            P = Math.max(0, P + change);
        } else if (mode == Mode.KD) {
            D = Math.max(0, D + change);
        } else {
            F = Math.max(0, F + change);
        }
    }

    private void applyPIDF() {
        if (mode == Mode.KF) {
            shooter.setVelocityPIDFCoefficients(0, 0, 0, F);
        } else if (mode == Mode.KP) {
            shooter.setVelocityPIDFCoefficients(P, 0, 0, F);
        } else {
            shooter.setVelocityPIDFCoefficients(P, 0, D, F);
        }
    }

    // spin up test
    private void startTest(double speed) {
        if (Math.abs(speed) > 1) {
            status = "Wait for shooter to stop, then press A";
            return;
        }
        if (!validSettings()) {
            status = "Check settings";
            return;
        }

        runTarget = target_speed;
        runDurationMs = TEST_DURATION_MS;
        spinUpTimeMs = -1;
        highestSpeed = 0;

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPIDF();
        timer.reset();
        shooter.setVelocity(runTarget);
        running = true;
        measuringSpinUp = mode == Mode.KP;
        status = "Running";
    }

    private boolean validSettings() {
        return Double.isFinite(P) && P >= 0
                && Double.isFinite(D) && D >= 0
                && Double.isFinite(F) && F >= 0
                && Double.isFinite(target_speed) && target_speed > 0
                && Double.isFinite(TEST_DURATION_MS) && TEST_DURATION_MS > 0;
    }

    private void updateTest(double speed) {
        double elapsedMs = timer.milliseconds();
        if (!Double.isFinite(speed)) {
            stop();
            status = "Speed reading error";
            return;
        }

        highestSpeed = Math.max(highestSpeed, speed);
        if (!measuringSpinUp) {
            return;
        }

        if (speed >= runTarget) {
            spinUpTimeMs = elapsedMs;
            measuringSpinUp = false;
            status = "Target reached; still running";
        } else if (elapsedMs >= runDurationMs) {
            measuringSpinUp = false;
            status = "Target not reached in time; still running";
        }
    }

    // driver station
    private void showTelemetry(double speed) {
        telemetry.addData("Status", status);
        showGain();

        if (mode == Mode.KF) {
            telemetry.addData("KF Speed", "%.1f t/s", target_speed);
        } else {
            telemetry.addData("Target speed", "%.1f t/s", target_speed);
        }

        if (mode == Mode.KP) {
            showSpinUpTime();
        } else if (mode == Mode.KD) {
            telemetry.addData("Highest speed", "%.1f t/s", highestSpeed);
        }

        telemetry.addData("Current speed", "%.1f t/s", speed);
        telemetry.addLine("A: Start   Y: Stop   X: Select");
        showGainSteps();
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Target speed", target_speed);
        packet.put("Current speed", speed);
        packet.put("Running", running);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    private void showGain() {
        if (mode == Mode.KF) {
            telemetry.addLine(String.format("KF = %.3f", F));
        } else if (mode == Mode.KP) {
            telemetry.addLine(String.format("KP = %.2f", P));
        } else {
            telemetry.addLine(String.format("KD = %.2f", D));
        }
    }

    private void showSpinUpTime() {
        if (spinUpTimeMs >= 0) {
            telemetry.addData("Spin up time", "%.1f ms", spinUpTimeMs);
        } else if (running && !measuringSpinUp) {
            telemetry.addData("Spin up time", "Restart to measure");
        } else {
            telemetry.addData("Spin up time", "Not reached");
        }
    }

    private void showGainSteps() {
        if (mode == Mode.KP) {
            telemetry.addLine(String.format("up +%.0f   down -%.1f", upStep(), downStep()));
        } else {
            telemetry.addLine(String.format("up +%.1f   down -%.2f", upStep(), downStep()));
        }
    }
}

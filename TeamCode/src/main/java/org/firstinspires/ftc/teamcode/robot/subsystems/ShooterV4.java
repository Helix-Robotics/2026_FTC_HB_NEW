package org.firstinspires.ftc.teamcode.robot.subsystems;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class ShooterV4 extends ShooterAbstract {

    public static double V4_SHOOTER_P = 87.0;
    public static double V4_SHOOTER_I = 0.0;
    public static double V4_SHOOTER_D = 1.25;
    public static double V4_SHOOTER_F = 11.75; //15.67;

    public static double V4_SHOOTER_P_FAR = 87.0;
    public static double V4_SHOOTER_I_FAR = 0.0;
    public static double V4_SHOOTER_D_FAR = 1.25;
    public static double V4_SHOOTER_F_FAR = 11.80; //15.67;

    public static double V4_TARGET_VELOCITY = 1175.0; //  1160.0;
    public static double V4_MIN_VELOCITY = 1125.0; // 1110.0;

    public static int V4_READY_CYCLES = 2; //2
    public static int V4_FEED_DELAY_CYCLES = 0;

    public static boolean isV3 = false;


    public ShooterV4(HardwareMap hw, Feeder feeder, Intake intake, Light light) {
        super(hw, feeder, intake, light);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    @Override
    protected boolean usesV3Alignment() {
        return isV3;
    }

    @Override
    public void updateShooterPID() {
        setShooterPID(V4_SHOOTER_P, V4_SHOOTER_I, V4_SHOOTER_D, V4_SHOOTER_F);
    }

    @Override
    public void updateShooterPIDFar() {
        setShooterPID(V4_SHOOTER_P_FAR, V4_SHOOTER_I_FAR, V4_SHOOTER_D_FAR, V4_SHOOTER_F_FAR);
    }

    @Override
    public void setShooterVelocity() {
        this.targetVelocity = V4_TARGET_VELOCITY;
        this.minVelocity = V4_MIN_VELOCITY;
    }

    @Override
    public void setCycles(){
        readyCycles = V4_READY_CYCLES;
        feedDelayCycles = V4_FEED_DELAY_CYCLES;
    }



    @Override
    public boolean isReady() {

        double vel = getVelocity();
        boolean isReadyVal = (vel > minVelocity);
        return isReadyVal;
    }

    private class LaunchV4 implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            updateShooterPID();
            setHold(false);
            robot.intakeDirection(true);
            robot.feederDirection(false);
            rpmSet(1125.0);

            shoot(true, 3, false, false);
            packet.put("Launch Status:", launchState);
            if (launchState != LaunchState.IDLE){
                return true;
            }
            return false;
        }
    }

    @Override
    public Action launchAction() {
        return new LaunchV4();
    }


    private class SpinUpShooterAuto implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            updateShooterPID();
            robot.setShooterVelocity(1105.0);
            return false;
        }
    }

    @Override
    public Action spinUpShooterAuto() {
        return new SpinUpShooterAuto();
    }


    private class closeLaunch implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            updateShooterPID();
            setHold(false);
            robot.intakeDirection(true);
            robot.feederDirection(false);
            rpmSet(1110.0);

            shoot(true, 3, false, false);
            packet.put("Launch Status:", launchState);
            if (launchState != LaunchState.IDLE){
                return true;
            }
            return false;
        }
    }

    @Override
    public Action closeLaunchAction() {
        return new closeLaunch();
    }
}



package org.firstinspires.ftc.teamcode.autos.v4_Nationals;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.CommandAbstract;
import org.firstinspires.ftc.teamcode.commands.CommandsV4;
import org.firstinspires.ftc.teamcode.robot.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.utils.Localizer;

import java.util.Arrays;

@Config
@Autonomous(name = "Blue Two Tip Auto Main Side Push", group = "Autonomous")
public class BlueTwoTipAutoMainSidePush extends LinearOpMode {

    protected CommandAbstract robot;


    @Override
    public void runOpMode() {

        Pose2d initialPose = new Pose2d(
                60,
                -14,
                Math.toRadians(-0.1)
        );

        robot = new CommandsV4(hardwareMap, initialPose);
        robot.setIsBlue(true);
        robot.intakeDirection(true);
        robot.feederDirection(false);

        MecanumDrive md = robot.drivetrain;
        Localizer localizer = md.getLocalizer();


        TrajectoryActionBuilder preloadPath = md.actionBuilder(initialPose)
                .strafeToConstantHeading(new Vector2d(59, -10.75), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder flowerApproachPath = preloadPath.endTrajectory().fresh()


                .strafeToLinearHeading(new Vector2d(24, -48.58), Math.toRadians(-90), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder flowerEntryPath = flowerApproachPath.endTrajectory().fresh()
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -56.75), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40));




        TrajectoryActionBuilder flowerPickupPath = flowerEntryPath.endTrajectory().fresh()

                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -54.75), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(26.7575, -56.75), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -54.75), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(26.7575, -56.75), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -54.75), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40));





        TrajectoryActionBuilder pushRobotPath = flowerPickupPath.endTrajectory().fresh()
                .setTangent(Math.atan2(-0.25, -22.5))
                .splineToSplineHeading(new Pose2d(1.5, -55, Math.toRadians(-0.1)), Math.toRadians(180), pathVelocity(45, Math.toRadians(225)), new ProfileAccelConstraint(-40, 50))
                .strafeToConstantHeading(new Vector2d(-3.5, -55), pathVelocity(25, Math.toRadians(225)), new ProfileAccelConstraint(-40, 40));

        TrajectoryActionBuilder secondShotPath = pushRobotPath.endTrajectory().fresh()
                .setTangent(Math.toRadians(10))
                .splineToConstantHeading(new Vector2d(6.5, -49.8), Math.toRadians(90), pathVelocity(45, Math.toRadians(225)), new ProfileAccelConstraint(-40, 50))
                .splineToConstantHeading(new Vector2d(-22, -36.8), Math.toRadians(180), pathVelocity(45, Math.toRadians(225)), new ProfileAccelConstraint(-40, 50))
                .strafeToConstantHeading(new Vector2d(-30, -36.8), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .afterDisp(0, new SequentialAction(
                        robot.arm.armUpAction(),
                        robot.intake.spinUpIntake(),
                        robot.feeder.startFeedAction(),
                        robot.shooter.spinUpShooterAuto()
                ))
                .strafeToConstantHeading(new Vector2d(-34, -36.8), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .afterDisp(0, robot.intake.stopIntake())
                .splineToSplineHeading(new Pose2d(-48, -16, Math.toRadians(180)), Math.toRadians(135), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .splineToConstantHeading(new Vector2d(-57, -10), Math.toRadians(180), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(-58.5, -10), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder nextApproachPath = secondShotPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(-48, -18), Math.toRadians(180), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder nextEntryPath = nextApproachPath.endTrajectory().fresh()
                .setTangent(Math.toRadians(-90))
                .splineToConstantHeading(new Vector2d(-48, -22.5), Math.toRadians(180), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(-57, -22.5), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder nextPickupPath = nextEntryPath.endTrajectory().fresh()
                .waitSeconds(0.5)
                .strafeToConstantHeading(new Vector2d(-55, -23), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(-57.25, -22.0), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .waitSeconds(0.3);

        TrajectoryActionBuilder thirdShotPath = nextPickupPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(-54, -25), Math.toRadians(-154), pathVelocity(40, Math.toRadians(225)), new ProfileAccelConstraint(-30, 40))
                .waitSeconds(0.25);

        TrajectoryActionBuilder parkPath = thirdShotPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(-48.78,  -54.266), Math.toRadians(180), pathVelocity(67, Math.toRadians(225)), new ProfileAccelConstraint(-67, 67));








        while (!isStopRequested() && !opModeIsActive()) {

            localizer.update();
            Pose2d position = localizer.getPose();

            telemetry.addData("X", position.position.x);
            telemetry.addData("Y", position.position.y);
            telemetry.addData(
                    "deg",
                    Math.toDegrees(position.heading.toDouble())
            );
            telemetry.update();
        }

        waitForStart();

        if (isStopRequested()) return;

        Action toPreload = preloadPath.build();
        Action enterFlower = flowerEntryPath.build();
        Action approachFlower = flowerApproachPath.build();
        Action collectFlower = flowerPickupPath.build();
        Action pushRobot = pushRobotPath.build();
        Action toSecondShot = secondShotPath.build();
        Action approachNext = nextApproachPath.build();
        Action enterNext = nextEntryPath.build();
        Action collectNext = nextPickupPath.build();
        Action toThirdShot = thirdShotPath.build();
        Action park = parkPath.build();


        runActionSafely(
                new SequentialAction(
                        robot.arm.armUpAction(),
                        toPreload,
                        robot.shooter.launchAction(),
                        approachFlower,

                        robot.arm.flowerShakeUp(),
                        robot.arm.armDownAction(),
                        enterFlower,


                        new ParallelAction(


                                robot.arm.armDownAction(),
                                robot.intake.spinUpIntake(),
                                robot.feeder.startFeedAction()
                        ),

                        collectFlower,
                        pushRobot,


                        robot.intake.spinUpIntake(),
                        robot.feeder.startFeedAction(),


                        toSecondShot,
                        robot.shooter.launchAction(),

                        robot.intake.stopIntake(),
                        new ParallelAction(
                                approachNext,
                                robot.intake.spinUpIntake(),
                                robot.arm.armDownAction(),
                                robot.feeder.startFeedAction()
                        ),
                        enterNext,
                        robot.shooter.spinUpShooterAuto(),
                        collectNext,
                        robot.arm.flowerShakeUp(),
                        robot.arm.armDownAction(),
                        toThirdShot,
                        robot.intake.spinUpIntake(),
                        robot.feeder.startFeedAction(),
                        robot.shooter.closeLaunchAction(),
                        park,
                        robot.arm.armUpAction()


                ),
                29.5,
                28.5
        );
    }


    private VelConstraint pathVelocity(double maxWheelVel, double maxAngVel) {
        MecanumKinematics kinematics = new MecanumKinematics(
                MecanumDrive.PARAMS.inPerTick * MecanumDrive.PARAMS.trackWidthTicks,
                MecanumDrive.PARAMS.inPerTick / MecanumDrive.PARAMS.lateralInPerTick);
        return new MinVelConstraint(Arrays.asList(
                kinematics.new WheelVelConstraint(maxWheelVel),
                new AngularVelConstraint(maxAngVel)));
    }

    private void runActionSafely(
            Action action,
            double timeoutSeconds,
            double goHome
    ) {

        ElapsedTime timer = new ElapsedTime();
        TelemetryPacket packet = new TelemetryPacket();
        boolean goingHome = false;

        while (opModeIsActive() && timer.seconds() < timeoutSeconds) {

            if (!goingHome && timer.seconds() > goHome) {

                goingHome = true;

                robot.stopshoot();
                robot.intake.stop();

                MecanumDrive md = robot.drivetrain;
                Localizer localizer = md.getLocalizer();
                localizer.update();

                action = robot.drivetrain
                        .actionBuilder(localizer.getPose())
                        .strafeToLinearHeading(new Vector2d(-48.78,  -54.266), Math.toRadians(180), pathVelocity(67, Math.toRadians(225)), new ProfileAccelConstraint(-67, 67))
                        .build();
            }

            if (!action.run(packet)) {
                break;
            }

            telemetry.addData("Time", timer.seconds());
            telemetry.update();
            idle();
        }


        robot.stopshoot();
        robot.setPower(0);
        robot.intake.stop();

        robot.drivetrain.setDrivePowers(
                new PoseVelocity2d(
                        new Vector2d(0, 0),
                        0
                )
        );
    }
}

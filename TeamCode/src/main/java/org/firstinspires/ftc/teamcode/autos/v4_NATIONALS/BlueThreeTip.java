package org.firstinspires.ftc.teamcode.autos.v4_NATIONALS;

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
@Autonomous(name = "Blue Three Tip", group = "Autonomous")
public class BlueThreeTip extends LinearOpMode {
    private static final double MAX_ANGULAR_VELOCITY = Math.PI * 1.25;
    private static final double PARK_DEADLINE_SECONDS = 26.0;
    private static final double STOP_SECONDS = 29.5;

    protected CommandAbstract robot;

    @Override
    public void runOpMode() {
        Pose2d initialPose = new Pose2d(60, -14, Math.toRadians(-0.1));

        robot = new CommandsV4(hardwareMap, initialPose);
        robot.setIsBlue(true);
        robot.intakeDirection(true);
        robot.feederDirection(false);

        MecanumDrive drive = robot.drivetrain;
        Localizer localizer = drive.getLocalizer();

        TrajectoryActionBuilder preloadPath = drive.actionBuilder(initialPose)
                .strafeToConstantHeading(new Vector2d(59, -10.75),
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder flowerApproach = preloadPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(24, -48.58), -Math.PI / 2,
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder flowerEntry = flowerApproach.endTrajectory().fresh()
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -56.75),
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder collectFlower = flowerEntry.endTrajectory().fresh()
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -54.75),
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(26.7575, -56.75),
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40))
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -54.75),
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(26.7575, -56.75),
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40))
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(24, -54.75),
                        pathVelocity(40), new ProfileAccelConstraint(-30, 40));

        TrajectoryActionBuilder returnFromFlower = collectFlower.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(59, -10.75), Math.toRadians(-0.1),
                        pathVelocity(45), new ProfileAccelConstraint(-40, 50));

        TrajectoryActionBuilder collectGarden = returnFromFlower.endTrajectory().fresh()
                .setTangent(Math.toRadians(-100))
                .splineToSplineHeading(new Pose2d(56, -38, -Math.PI / 2), Math.toRadians(-68),
                        pathVelocity(45), new ProfileAccelConstraint(-40, 50))
                .splineToConstantHeading(new Vector2d(61, -48), -Math.PI / 2,
                        pathVelocity(32), new ProfileAccelConstraint(-30, 40))
                .strafeToConstantHeading(new Vector2d(61, -60),
                        pathVelocity(24), new ProfileAccelConstraint(-25, 30));

        TrajectoryActionBuilder returnFromGarden = collectGarden.endTrajectory().fresh()
                // Back away from the corner while holding the pickup heading.
                .strafeToConstantHeading(new Vector2d(56, -43),
                        pathVelocity(32), new ProfileAccelConstraint(-30, 40))
                .splineToSplineHeading(new Pose2d(59, -10.75, Math.toRadians(-0.1)), Math.toRadians(85),
                        pathVelocity(45), new ProfileAccelConstraint(-40, 50));

        TrajectoryActionBuilder parkPath = returnFromGarden.endTrajectory().fresh()
                .setTangent(Math.toRadians(-138))
                // Match the exit tangent to the final straight segment.
                .splineToConstantHeading(new Vector2d(30, -36.5), Math.atan2(-17.5, -48),
                        pathVelocity(67), new ProfileAccelConstraint(-67, 67))
                .strafeToConstantHeading(new Vector2d(-18, -54),
                        pathVelocity(67), new ProfileAccelConstraint(-67, 67));

        while (!isStopRequested() && !opModeIsActive()) {
            localizer.update();
            Pose2d pose = localizer.getPose();
            telemetry.addData("X", pose.position.x);
            telemetry.addData("Y", pose.position.y);
            telemetry.addData("deg", Math.toDegrees(pose.heading.toDouble()));
            telemetry.update();
            idle();
        }

        waitForStart();
        if (isStopRequested()) return;

        Action cycle = new SequentialAction(
                robot.arm.armUpAction(),
                preloadPath.build(),
                robot.shooter.launchAction(),

                flowerApproach.build(),
                robot.arm.flowerShakeUp(),
                robot.arm.armDownAction(),
                flowerEntry.build(),
                new ParallelAction(robot.intake.spinUpIntake(), robot.feeder.startFeedAction()),
                collectFlower.build(),
                new ParallelAction(returnFromFlower.build(), robot.arm.armUpAction(),
                        robot.shooter.spinUpShooterAuto()),
                robot.vision.checkForBlueSideTag(),
                robot.shooter.launchAction(),

                new ParallelAction(collectGarden.build(),
                        robot.intake.spinUpIntake(), robot.feeder.startFeedAction()),
                new ParallelAction(returnFromGarden.build(), robot.shooter.spinUpShooterAuto()),
                robot.shooter.launchAction()
        );
        runAndPark(cycle, parkPath.build(), drive, localizer);
    }

    private void runAndPark(Action cycle, Action park, MecanumDrive drive, Localizer localizer) {
        ElapsedTime timer = new ElapsedTime();
        TelemetryPacket packet = new TelemetryPacket();
        Action current = cycle;
        boolean parking = false;

        try {
            while (opModeIsActive() && timer.seconds() < STOP_SECONDS) {
                if (!parking && timer.seconds() >= PARK_DEADLINE_SECONDS) {
                    parking = true;
                    robot.stopshoot();
                    robot.intake.stop();
                    localizer.update();
                    Pose2d pose = localizer.getPose();
                    TrajectoryActionBuilder emergencyPark = drive.actionBuilder(pose);
                    VelConstraint velocity = pathVelocity(67);
                    ProfileAccelConstraint acceleration = new ProfileAccelConstraint(-67, 67);
                    if (pose.position.x > 30 && pose.position.y > -36.5) {
                        emergencyPark = emergencyPark.strafeToLinearHeading(new Vector2d(30, -36.5),
                                Math.toRadians(-0.1), velocity, acceleration);
                    }
                    current = emergencyPark.strafeToLinearHeading(new Vector2d(-18, -54),
                            Math.toRadians(-0.1), velocity, acceleration).build();
                }

                if (!current.run(packet)) {
                    if (parking) break;
                    parking = true;
                    robot.stopshoot();
                    robot.intake.stop();
                    current = park;
                }

                telemetry.addData("Time", timer.seconds());
                telemetry.update();
                idle();
            }
        } finally {
            robot.stopshoot();
            robot.setPower(0);
            robot.intake.stop();
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }
    }

    private VelConstraint pathVelocity(double maxWheelVelocity) {
        MecanumKinematics kinematics = new MecanumKinematics(
                MecanumDrive.PARAMS.inPerTick * MecanumDrive.PARAMS.trackWidthTicks,
                MecanumDrive.PARAMS.inPerTick / MecanumDrive.PARAMS.lateralInPerTick);
        return new MinVelConstraint(Arrays.asList(
                kinematics.new WheelVelConstraint(maxWheelVelocity),
                new AngularVelConstraint(MAX_ANGULAR_VELOCITY)));
    }
}

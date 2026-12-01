package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueDark;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import javax.imageio.ImageIO;
import java.awt.image.BufferedImage;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class MeepMeepTesting {
    // Match the Nationals robot's default MecanumDrive calibration.
    private static final double NATIONALS_TRACK_WIDTH = 5975.4480602345975 / (19.89436789 * 25.4);
    private static final double NATIONALS_MAX_ANGULAR_VELOCITY = Math.PI * 1.25;

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);
        String route = args.length > 0 ? args[0] : "three-tip";
        boolean bothNoPush = "no-push".equalsIgnoreCase(route);
        boolean redNoPush = bothNoPush || "red-no-push".equalsIgnoreCase(route);
        boolean blueNoPush = bothNoPush || "blue-no-push".equalsIgnoreCase(route);
        boolean bothThreeTip = "three-tip".equalsIgnoreCase(route);
        boolean redThreeTip = bothThreeTip || "red-three-tip".equalsIgnoreCase(route);
        boolean blueThreeTip = bothThreeTip || "blue-three-tip".equalsIgnoreCase(route);
        boolean showBoth = "both".equalsIgnoreCase(route);
        boolean showRed = showBoth || redNoPush || redThreeTip || "red".equalsIgnoreCase(route);
        boolean showBlue = showBoth || blueNoPush || blueThreeTip || "blue".equalsIgnoreCase(route);
        if (showRed) {
            meepMeep.addEntity(buildBot(meepMeep, false, redNoPush, redThreeTip));
        }
        if (showBlue) {
            meepMeep.addEntity(buildBot(meepMeep, true, blueNoPush, blueThreeTip));
        }
        if (!showRed && !showBlue) {
            meepMeep.addEntity(buildRedPassiveBot(meepMeep));
        }

        BufferedImage customField;
        try {
            customField = ImageIO.read(new File(
                    "C:/Users/mcmat/Downloads/2026_FTC_HB_NEW/MeepMeepTesting/src/main/java/com/example/meepmeeptesting/biobuzz-map.png"));
        } catch (IOException e) {
            customField = null;
        }
        if (customField != null) {
            meepMeep.setBackground(customField);
        } else {
            meepMeep.setBackground(MeepMeep.Background.FIELD_POWERPLAY_OFFICIAL);
        }

        meepMeep.setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .start();
    }

    private static RoadRunnerBotEntity buildRedPassiveBot(MeepMeep meepMeep) {
        Pose2d initialPose = new Pose2d(59, 10, 0);
        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setColorScheme(new ColorSchemeRedDark())
                .setStartPose(initialPose)
                .setConstraints(40, 40, NATIONALS_MAX_ANGULAR_VELOCITY,
                        NATIONALS_MAX_ANGULAR_VELOCITY, NATIONALS_TRACK_WIDTH)
                .build();
        bot.runAction(buildRedPassiveRoute(bot.getDrive().actionBuilder(initialPose)));
        return bot;
    }

    private static SequentialAction buildRedPassiveRoute(TrajectoryActionBuilder builder) {
        MecanumKinematics kinematics = new MecanumKinematics(NATIONALS_TRACK_WIDTH);
        VelConstraint velocity = pathVelocity(kinematics, 40, NATIONALS_MAX_ANGULAR_VELOCITY);
        ProfileAccelConstraint acceleration = new ProfileAccelConstraint(-30, 40);
        Vector2d pickup = new Vector2d(56.5, 22.5);

        // RedPassiveAuto uses tab1 to seed tab2 and starts driving with tab2.
        TrajectoryActionBuilder approachPath = builder
                .strafeToConstantHeading(new Vector2d(58.5, 10), velocity, acceleration)
                .endTrajectory().fresh()
                .setTangent(Math.PI)
                .splineToConstantHeading(new Vector2d(47.19, 22.5), Math.PI / 2, velocity, acceleration);

        TrajectoryActionBuilder entryPath = approachPath.endTrajectory().fresh()
                .strafeToLinearHeading(pickup, 0, velocity, acceleration);

        TrajectoryActionBuilder pickupPath = entryPath.endTrajectory().fresh()
                .strafeToConstantHeading(new Vector2d(54.5, 22.5), velocity, acceleration)
                .strafeToConstantHeading(pickup, velocity, acceleration);

        TrajectoryActionBuilder shotPath = pickupPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(53, 25), Math.toRadians(12.5), velocity, acceleration)
                .waitSeconds(0.25);

        TrajectoryActionBuilder parkPath = shotPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(47, 57.266), 0, velocity, acceleration);

        return new SequentialAction(approachPath.build(), entryPath.build(), pickupPath.build(), shotPath.build(),
                parkPath.build());
    }

    private static RoadRunnerBotEntity buildBot(MeepMeep meepMeep, boolean blue, boolean noPush, boolean threeTip) {
        Pose2d initialPose = blue ? new Pose2d(60, -14, Math.toRadians(-0.1))
                : new Pose2d(-60, 14, Math.toRadians(179.9));
        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setColorScheme(blue ? new ColorSchemeBlueDark() : new ColorSchemeRedDark())
                .setStartPose(initialPose)
                .setConstraints(40, 40, NATIONALS_MAX_ANGULAR_VELOCITY,
                        NATIONALS_MAX_ANGULAR_VELOCITY, NATIONALS_TRACK_WIDTH)
                .build();
        TrajectoryActionBuilder builder = bot.getDrive().actionBuilder(initialPose);
        bot.runAction(threeTip ? buildThreeTipRoute(builder, blue) : buildRoute(builder, blue, noPush));
        return bot;
    }

    private static SequentialAction buildRoute(TrajectoryActionBuilder builder, boolean blue, boolean noPush) {
        double side = blue ? -1 : 1;
        double rotation = blue ? Math.PI : 0;
        MecanumKinematics kinematics = new MecanumKinematics(NATIONALS_TRACK_WIDTH);
        VelConstraint driveVelocity = pathVelocity(kinematics, 40, NATIONALS_MAX_ANGULAR_VELOCITY);
        ProfileAccelConstraint driveAcceleration = new ProfileAccelConstraint(-30, 40);
        Vector2d flower = new Vector2d(-26.7575, 56.75).times(side);
        Vector2d flowerBackoff = new Vector2d(-24, 54.75).times(side);
        Vector2d flowerEntry = new Vector2d(-24, 56.75).times(side);

        TrajectoryActionBuilder preloadPath = builder
                .strafeToConstantHeading(new Vector2d(-59, 10.75).times(side),
                        driveVelocity, driveAcceleration);

        TrajectoryActionBuilder flowerApproachPath = preloadPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(-24, 48.58).times(side),
                        Math.toRadians(90) + rotation,
                        driveVelocity, driveAcceleration);

        TrajectoryActionBuilder flowerEntryPath = flowerApproachPath.endTrajectory().fresh()
                .waitSeconds(0.25)
                .strafeToConstantHeading(flowerEntry, driveVelocity, driveAcceleration);

        TrajectoryActionBuilder flowerPickupPath = flowerEntryPath.endTrajectory().fresh()
                .waitSeconds(0.25)
                .strafeToConstantHeading(flowerBackoff, driveVelocity, driveAcceleration)
                .strafeToConstantHeading(flower, driveVelocity, driveAcceleration)
                .waitSeconds(0.25)
                .strafeToConstantHeading(flowerBackoff, driveVelocity, driveAcceleration)
                .strafeToConstantHeading(flower, driveVelocity, driveAcceleration)
                .waitSeconds(0.25)
                .strafeToConstantHeading(flowerBackoff, driveVelocity, driveAcceleration);

        List<Action> actions = new ArrayList<>(Arrays.asList(preloadPath.build(), flowerApproachPath.build(),
                flowerEntryPath.build(), flowerPickupPath.build()));
        double hivePassY = 36.8;
        double passHeading = Math.toRadians(179.9) + rotation;
        Vector2d hivePass = new Vector2d(22, hivePassY).times(side);
        VelConstraint detourVelocity = pathVelocity(kinematics, 45, NATIONALS_MAX_ANGULAR_VELOCITY);
        ProfileAccelConstraint detourAcceleration = new ProfileAccelConstraint(-40, 50);
        TrajectoryActionBuilder toHivePass = flowerPickupPath.endTrajectory().fresh();
        if (noPush) {
            toHivePass = toHivePass.setTangent(Math.toRadians(-70) + rotation)
                    .splineToConstantHeading(new Vector2d(-13, hivePassY).times(side), rotation,
                            detourVelocity, detourAcceleration)
                    .splineToConstantHeading(hivePass, rotation,
                            detourVelocity, detourAcceleration);
        } else {
            Vector2d pushContact = new Vector2d(-1.5, 55).times(side);
            double approachTangent = Math.atan2(pushContact.y - flowerBackoff.y, pushContact.x - flowerBackoff.x);
            VelConstraint pushVelocity = pathVelocity(kinematics, 25, NATIONALS_MAX_ANGULAR_VELOCITY);
            ProfileAccelConstraint pushAcceleration = new ProfileAccelConstraint(-40, 40);
            TrajectoryActionBuilder pushRobotPath = toHivePass.setTangent(approachTangent)
                    .splineToSplineHeading(new Pose2d(pushContact, passHeading), rotation,
                            detourVelocity, detourAcceleration)
                    .strafeToConstantHeading(new Vector2d(pushContact.x + 5 * side, pushContact.y),
                            pushVelocity, pushAcceleration);
            actions.add(pushRobotPath.build());
            toHivePass = pushRobotPath.endTrajectory().fresh()
                    .setTangent(Math.toRadians(190) + rotation)
                    .splineToConstantHeading(new Vector2d(pushContact.x - 5 * side, pushContact.y - 5.2 * side),
                            -Math.PI / 2 + rotation, detourVelocity, detourAcceleration)
                    .splineToConstantHeading(hivePass, rotation, detourVelocity, detourAcceleration);
        }
        TrajectoryActionBuilder secondShotPath = toHivePass
                .strafeToConstantHeading(new Vector2d(30, hivePassY).times(side), driveVelocity, driveAcceleration)
                .strafeToConstantHeading(new Vector2d(34, hivePassY).times(side), driveVelocity, driveAcceleration)
                .splineToSplineHeading(new Pose2d(new Vector2d(48, 16).times(side), rotation),
                        Math.toRadians(-45) + rotation, driveVelocity, driveAcceleration)
                .splineToConstantHeading(new Vector2d(57, 10).times(side), rotation, driveVelocity, driveAcceleration)
                .strafeToConstantHeading(new Vector2d(58.5, 10).times(side), driveVelocity, driveAcceleration);

        TrajectoryActionBuilder nextApproachPath = secondShotPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(48, 18).times(side), rotation, driveVelocity, driveAcceleration);
        TrajectoryActionBuilder nextEntryPath = nextApproachPath.endTrajectory().fresh()
                .setTangent(Math.PI / 2 + rotation)
                .splineToConstantHeading(new Vector2d(48, 22.5).times(side), rotation, driveVelocity, driveAcceleration)
                .strafeToConstantHeading(new Vector2d(57, 22.5).times(side), driveVelocity, driveAcceleration);
        TrajectoryActionBuilder nextPickupPath = nextEntryPath.endTrajectory().fresh()
                .waitSeconds(0.5)
                .strafeToConstantHeading(new Vector2d(55, 23).times(side), driveVelocity, driveAcceleration)
                .strafeToConstantHeading(new Vector2d(57.25, 22).times(side), driveVelocity, driveAcceleration)
                .waitSeconds(0.3);
        TrajectoryActionBuilder thirdShotPath = nextPickupPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(54, 25).times(side), Math.toRadians(26) + rotation,
                        driveVelocity, driveAcceleration)
                .waitSeconds(0.25);
        TrajectoryActionBuilder parkPath = thirdShotPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(48.78, 54.266).times(side), rotation,
                        pathVelocity(kinematics, 67, NATIONALS_MAX_ANGULAR_VELOCITY),
                        new ProfileAccelConstraint(-67, 67));

        // Play the drivetrain route and its explicit waits without FTC hardware actions.
        actions.addAll(Arrays.asList(secondShotPath.build(), nextApproachPath.build(), nextEntryPath.build(),
                nextPickupPath.build(), thirdShotPath.build(), parkPath.build()));
        return new SequentialAction(actions);
    }

    private static SequentialAction buildThreeTipRoute(TrajectoryActionBuilder builder, boolean blue) {
        double side = blue ? -1 : 1;
        double rotation = blue ? Math.PI : 0;
        double shootingHeading = Math.toRadians(179.9) + rotation;
        Vector2d shootingSpot = new Vector2d(-59, 10.75).times(side);
        Vector2d flowerBackoff = new Vector2d(-24, 54.75).times(side);
        Vector2d flowerPickup = new Vector2d(-26.7575, 56.75).times(side);
        MecanumKinematics kinematics = new MecanumKinematics(NATIONALS_TRACK_WIDTH);
        VelConstraint driveVelocity = pathVelocity(kinematics, 40, NATIONALS_MAX_ANGULAR_VELOCITY);
        ProfileAccelConstraint driveAcceleration = new ProfileAccelConstraint(-30, 40);
        VelConstraint transitVelocity = pathVelocity(kinematics, 45, NATIONALS_MAX_ANGULAR_VELOCITY);
        ProfileAccelConstraint transitAcceleration = new ProfileAccelConstraint(-40, 50);

        TrajectoryActionBuilder preloadPath = builder
                .strafeToConstantHeading(shootingSpot, driveVelocity, driveAcceleration);
        TrajectoryActionBuilder flowerApproach = preloadPath.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(-24, 48.58).times(side), Math.PI / 2 + rotation,
                        driveVelocity, driveAcceleration);
        TrajectoryActionBuilder flowerEntry = flowerApproach.endTrajectory().fresh()
                .waitSeconds(0.25)
                .strafeToConstantHeading(new Vector2d(-24, 56.75).times(side), driveVelocity, driveAcceleration);
        TrajectoryActionBuilder collectFlower = flowerEntry.endTrajectory().fresh()
                .waitSeconds(0.25)
                .strafeToConstantHeading(flowerBackoff, driveVelocity, driveAcceleration)
                .strafeToConstantHeading(flowerPickup, driveVelocity, driveAcceleration)
                .waitSeconds(0.25)
                .strafeToConstantHeading(flowerBackoff, driveVelocity, driveAcceleration)
                .strafeToConstantHeading(flowerPickup, driveVelocity, driveAcceleration)
                .waitSeconds(0.25)
                .strafeToConstantHeading(flowerBackoff, driveVelocity, driveAcceleration);
        TrajectoryActionBuilder returnFromFlower = collectFlower.endTrajectory().fresh()
                .strafeToLinearHeading(shootingSpot, shootingHeading, transitVelocity, transitAcceleration);
        TrajectoryActionBuilder collectGarden = returnFromFlower.endTrajectory().fresh()
                .setTangent(Math.toRadians(80) + rotation)
                .splineToSplineHeading(new Pose2d(new Vector2d(-56, 38).times(side), Math.PI / 2 + rotation),
                        Math.toRadians(112) + rotation,
                        transitVelocity, transitAcceleration)
                .splineToConstantHeading(new Vector2d(-61, 48).times(side), Math.PI / 2 + rotation,
                        pathVelocity(kinematics, 32, NATIONALS_MAX_ANGULAR_VELOCITY), driveAcceleration)
                .strafeToConstantHeading(new Vector2d(-61, 60).times(side),
                        pathVelocity(kinematics, 24, NATIONALS_MAX_ANGULAR_VELOCITY),
                        new ProfileAccelConstraint(-25, 30));
        TrajectoryActionBuilder returnFromGarden = collectGarden.endTrajectory().fresh()
                .strafeToConstantHeading(new Vector2d(-56, 43).times(side),
                        pathVelocity(kinematics, 32, NATIONALS_MAX_ANGULAR_VELOCITY), driveAcceleration)
                .splineToSplineHeading(new Pose2d(shootingSpot, shootingHeading), Math.toRadians(-95) + rotation,
                        transitVelocity, transitAcceleration);
        Action park = buildThreeTipParkPath(returnFromGarden.endTrajectory().fresh(), side, rotation, kinematics)
                .build();

        // Preview the drive path when the alliance tag is detected at the shooting spot.
        return new SequentialAction(preloadPath.build(), flowerApproach.build(), flowerEntry.build(),
                collectFlower.build(), returnFromFlower.build(),
                collectGarden.build(), returnFromGarden.build(), park);
    }

    private static TrajectoryActionBuilder buildThreeTipParkPath(TrajectoryActionBuilder builder, double side,
                                                                 double rotation, MecanumKinematics kinematics) {
        // Arc above the hive, then continue straight until the robot's corner reaches the park tip.
        double clearingTangent = Math.atan2(17.5, 48) + rotation;
        VelConstraint velocity = pathVelocity(kinematics, 67, NATIONALS_MAX_ANGULAR_VELOCITY);
        ProfileAccelConstraint acceleration = new ProfileAccelConstraint(-67, 67);
        return builder.setTangent(Math.toRadians(42) + rotation)
                .splineToConstantHeading(new Vector2d(-30, 36.5).times(side), clearingTangent,
                        velocity, acceleration)
                .strafeToConstantHeading(new Vector2d(18, 54).times(side), velocity, acceleration);
    }

    private static VelConstraint pathVelocity(MecanumKinematics kinematics, double maxWheelVel, double maxAngVel) {
        return new MinVelConstraint(Arrays.asList(
                kinematics.new WheelVelConstraint(maxWheelVel),
                new AngularVelConstraint(maxAngVel)));
    }
}

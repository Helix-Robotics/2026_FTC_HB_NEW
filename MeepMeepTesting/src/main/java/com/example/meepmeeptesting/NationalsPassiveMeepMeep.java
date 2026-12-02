package com.example.meepmeeptesting;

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
import java.io.IOException;
import java.net.URL;
import java.util.Arrays;

public class NationalsPassiveMeepMeep {
    private static final double TRACK_WIDTH = 5975.4480602345975 / (19.89436789 * 25.4);
    private static final double MAX_WHEEL_VELOCITY = 40;
    private static final double MAX_ANGULAR_VELOCITY = Math.PI * 1.25;
    private static final ProfileAccelConstraint ACCELERATION = new ProfileAccelConstraint(-30, 40);

    public static void main(String[] args) throws IOException {
        URL field = NationalsPassiveMeepMeep.class.getResource("biobuzz-map.png");
        if (field == null) {
            throw new IOException("Missing BioBuzz field image");
        }

        MeepMeep meepMeep = new MeepMeep(800);
        meepMeep.setBackground(ImageIO.read(field));
        meepMeep.setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(buildBot(meepMeep, false))
                .addEntity(buildBot(meepMeep, true))
                .start();
    }

    private static RoadRunnerBotEntity buildBot(MeepMeep meepMeep, boolean blue) {
        Pose2d start = blue ? new Pose2d(-59, -10, Math.PI) : new Pose2d(59, 10, 0);
        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setColorScheme(blue ? new ColorSchemeBlueDark() : new ColorSchemeRedDark())
                .setStartPose(start)
                .setConstraints(MAX_WHEEL_VELOCITY, ACCELERATION.maxAccel, MAX_ANGULAR_VELOCITY,
                        MAX_ANGULAR_VELOCITY, TRACK_WIDTH)
                .build();
        bot.runAction(buildRoute(bot.getDrive().actionBuilder(start), blue));
        return bot;
    }

    private static SequentialAction buildRoute(TrajectoryActionBuilder builder, boolean blue) {
        double side = blue ? -1 : 1;
        double heading = blue ? Math.PI : 0;
        MecanumKinematics kinematics = new MecanumKinematics(TRACK_WIDTH);
        VelConstraint velocity = new MinVelConstraint(Arrays.asList(
                kinematics.new WheelVelConstraint(MAX_WHEEL_VELOCITY),
                new AngularVelConstraint(MAX_ANGULAR_VELOCITY)));

        TrajectoryActionBuilder preload = builder.strafeToLinearHeading(
                new Vector2d(58.5 * side, 10.25 * side), heading - Math.toRadians(6.5), velocity, ACCELERATION);
        TrajectoryActionBuilder preloadWait = preload.endTrajectory().fresh().waitSeconds(0.25);
        TrajectoryActionBuilder approach = preloadWait.endTrajectory().fresh().strafeToLinearHeading(
                new Vector2d(48 * side, 18 * side), heading, velocity, ACCELERATION);
        TrajectoryActionBuilder entry = approach.endTrajectory().fresh()
                .setTangent(side * Math.PI / 2)
                .splineToConstantHeading(new Vector2d(48 * side, 25.5 * side), heading, velocity, ACCELERATION)
                .strafeToConstantHeading(new Vector2d(56.5 * side, 25.5 * side), velocity, ACCELERATION);
        TrajectoryActionBuilder pickup = entry.endTrajectory().fresh()
                .waitSeconds(0.5)
                .strafeToConstantHeading(new Vector2d(54.5 * side, 25 * side), velocity, ACCELERATION)
                .strafeToConstantHeading(new Vector2d(56.5 * side, 26 * side), velocity, ACCELERATION)
                .waitSeconds(0.3);
        TrajectoryActionBuilder shot = pickup.endTrajectory().fresh()
                .strafeToLinearHeading(new Vector2d(53 * side, 25 * side), heading + Math.toRadians(27.5),
                        velocity, ACCELERATION)
                .waitSeconds(0.25);
        TrajectoryActionBuilder park = shot.endTrajectory().fresh().strafeToLinearHeading(
                new Vector2d(47 * side, 57.266 * side), heading, velocity, ACCELERATION);

        return new SequentialAction(preload.build(), preloadWait.build(), approach.build(), entry.build(),
                pickup.build(), shot.build(), park.build());
    }
}

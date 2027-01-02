package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.commands.CommandAbstract;
import org.firstinspires.ftc.teamcode.commands.CommandsV4;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterAbstract.LaunchState;

import java.util.List;

@Config
@TeleOp(name = "V4 Red Teleop")
public class MainV4Red extends MainV3Red {

    // hive lock stuff
    public static double kp = 0.05;
    public static double kd = 0.01;
    public static double maxTurnPower = 0.67;
    public static double HowMuchYouHaveToTurnTheJoyStickUntilItIsConsideredAManualTurn = 0.1;
    public static double switchSideInches = 3; // more responsive if lower
    public static double leftShootingOffset = 2.5;
    public static double rightShootingOffset = -2.5;

    private double maintainThisSavedHeading = Double.NaN;
    private double maintainThisSavedHeadingWhileShooting = Double.NaN;
    private boolean leftTriggerWasHeld;
    private boolean rightTriggerWasHeld;
    private double lastTagFrame = Double.NaN;
    private long lastTagFrameMs;
    private boolean hiveLock;
    private boolean hiveTriggerWasHeld;
    private double hiveHeading = Double.NaN;
    private double lastHiveFrame = Double.NaN;
    private boolean hasHiveTarget;
    private HiveTarget.AimPoint hiveAimPoint = HiveTarget.AimPoint.CENTER;

    private boolean slowMode = false;

    @Override
    public void init() {
        robot = new CommandsV4(hardwareMap, new Pose2d(0, 0, 0));
        CommandAbstract.alignStatus = CommandAbstract.ALIGN_STATUS.PENDING;
        maintainThisSavedHeading = Double.NaN;
        maintainThisSavedHeadingWhileShooting = Double.NaN;
        leftTriggerWasHeld = false;
        rightTriggerWasHeld = false;
        lastTagFrame = Double.NaN;

        hiveLock = false;
        hiveTriggerWasHeld = false;
        hiveHeading = Double.NaN;
        lastHiveFrame = Double.NaN;
        hasHiveTarget = false;
        hiveAimPoint = HiveTarget.AimPoint.CENTER;

        robot.drivetrain.setSlowMode(false);

        slowMode = false;

        robot.feederDirection(false);
        robot.intakeDirection(true);
        //robot.shooterDirection(true);
        robot.shooter.setHold(true);

        stateMachine = StateMachine.WAITING_FOR_START;
    }

    @Override
    public void loop() {

        robot.update();
        robot.feeder.update();

        bindCommonDriveTrain();
        List<Double> driveValues = bindDriveTrain();
        double turnStick = driveValues.get(2);

        boolean shotInProgress = robot.shooter.getLaunchState() != LaunchState.IDLE;
        updateHiveLockToggle(shotInProgress);

        boolean manualTurn = Math.abs(turnStick) > HowMuchYouHaveToTurnTheJoyStickUntilItIsConsideredAManualTurn;
        double heading = Math.toDegrees(robot.drivetrain.getGyroRadians());
        double turnRate = robot.drivetrain.getIMU().getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;

        updateHeldHeading(manualTurn, heading);

        boolean leftShootTriggerHeld = gamepad2.left_trigger > 0.75;
        boolean rightShootTriggerHeld = gamepad2.right_trigger > 0.75;
        boolean shootPressed = (leftShootTriggerHeld && !leftTriggerWasHeld) || (rightShootTriggerHeld && !rightTriggerWasHeld);
        leftTriggerWasHeld = leftShootTriggerHeld;
        rightTriggerWasHeld = rightShootTriggerHeld;
        if (shootPressed && !shotInProgress) {
            maintainThisSavedHeadingWhileShooting = heading;
        }
        updateHiveAim(manualTurn, !shotInProgress && !shootPressed, heading);

        /** Intake Related **/
        if (gamepad2.rightBumperWasPressed())
        {
            if (!robot.intake.checkOut())
            {
                robot.intake.out();
                robot.feeder.reverseFeed();
            }
            else
            {
                robot.intake.stop();
                robot.feeder.stopfeed();

            }
        }

        if (gamepad2.leftBumperWasPressed()) {
            robot.light.red();
            if (!robot.intake.checkIn())
            {
                robot.intake.in();
                robot.feeder.intakeSlowFeed();
            }
            else {
                robot.intake.stop();
                robot.feeder.stopfeed();
            }
        }

//        if (gamepad2.dpadUpWasPressed()) {
//
//            if (!robot.intake.holdIntakeCheck()) {
//                robot.intake.hold();
//                robot.feeder.stopfeed();
//            } else {
//                robot.intake.stop();
//                robot.feeder.stopfeed();
//            }
//        }

        if (gamepad2.aWasPressed() || gamepad2.bWasPressed()) {
            robot.stopshoot();
        }

        if (gamepad2.a) {  // this unjam feeder
            robot.light.pink();
            robot.intake.unjam();
            robot.feeder.reverseFeed();

        } else if (gamepad2.b) { // this unjam intake
            robot.light.purple();
            robot.intake.out();
            robot.feeder.intakeSlowFeed();

        } else {
            if (gamepad2.aWasReleased() || gamepad2.bWasReleased()) {
                robot.feeder.stopfeed();
                robot.intake.stop();
            }

            if (gamepad2.right_trigger > 0.5) {
                robot.shooter.updateShooterPID();
                robot.shooter.rpmSet(1140.0);
            }

            if (gamepad2.left_trigger > 0.5) {
                robot.shooter.updateShooterPIDFar();
                robot.shooter.rpmSet(1190.0);
            }

            if (gamepad2.y) {
                robot.stopshoot();
            } else {
                robot.shoot(shootPressed, 4, false, false);
            }

            if (gamepad2.xWasPressed()) {
                robot.setShooterVelocity(1140.0);
            }

        }

        if (gamepad1.y) {
            robot.upArm();
        }

        if (gamepad1.x) {
            robot.downArm();
        }

        if (gamepad1.b&& slowMode == false) {
            if (robot.drivetrain.getSlowMode()) {
                robot.drivetrain.setSlowMode(false);
            } else {
                robot.drivetrain.setSlowMode(true);
            }
        }

        if (gamepad1.b) {
            slowMode = true;
        } else {
            slowMode = false;
        }


        LaunchState launchState = robot.shooter.getLaunchState();
        double headingError = AngleUnit.normalizeDegrees(getDriveHeading(launchState) - heading);
        double turnPower = calculateTurnPower(turnStick, manualTurn, headingError, turnRate);

        if (Double.isFinite(heading)) {
            robot.drivetrain.driveFieldRelative(driveValues.get(0), driveValues.get(1), turnPower, launchState == LaunchState.LAUNCHING);
        } else {
            robot.drivetrain.drive(-driveValues.get(0), -driveValues.get(1), turnPower);
        }

        // telemetry
        TelemetryPacket packet = new TelemetryPacket();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        telemetryEssentials(telemetry, packet);
        telemetryIntake(telemetry, packet);
        //telemetryFeeder(telemetry, packet);
        telemetryShooter(telemetry, packet);
        telemetryShooting(telemetry, packet);
        displayHiveTelemetry(telemetry);
        telementryRoadRunner(telemetry, packet);

        /**Start of Drive Train Information **/
        //telemetryDrivetrain(telemetry, packet);
        /**End of Drive Train Information**/

        telemetry.addData("Intake Velocity", robot.intake.getVel());

        telemetry.update();
        dashboard.sendTelemetryPacket(packet);
    }

    private void updateHiveLockToggle(boolean shotInProgress) {
        boolean hiveTriggerHeld = gamepad1.left_trigger > 0.5;
        if (hiveTriggerHeld && !hiveTriggerWasHeld && !shotInProgress) {
            hiveLock = !hiveLock;
            hiveAimPoint = HiveTarget.AimPoint.CENTER;
        }
        hiveTriggerWasHeld = hiveTriggerHeld;
    }

    private void updateHeldHeading(boolean manualTurn, double heading) {
        if (!hiveLock || manualTurn || !Double.isFinite(heading)) {
            maintainThisSavedHeading = Double.NaN;
        } else if (gamepad1.a || !Double.isFinite(maintainThisSavedHeading)) {
            maintainThisSavedHeading = heading;
        }
    }

    private void updateHiveAim(boolean manualTurn, boolean canChooseAim, double heading) {
        LLResult frame = robot.vision.getLatestResult();
        boolean newFrame = isNewTagFrame(frame);

        if (!hiveLock || manualTurn || !newFrame || gamepad1.a || !Double.isFinite(heading)) {
            hasHiveTarget = false;
            if (hiveLock && manualTurn && newFrame) {
                lastHiveFrame = frame.getTimestamp();
            } else {
                lastHiveFrame = Double.NaN;
            }
        } else if (frame.getTimestamp() != lastHiveFrame) {
            lastHiveFrame = frame.getTimestamp();
            HiveTarget target = HiveTarget.find(frame.getFiducialResults(), robot.getIsBlue());
            hasHiveTarget = target != null;
            if (hasHiveTarget && canChooseAim) {
                hiveAimPoint = target.chooseAimPoint(hiveAimPoint, switchSideInches);
                hiveHeading = heading - target.angleTo(hiveAimPoint) - getHiveAimOffset();
            }
        }

        if (!hasHiveTarget && Double.isFinite(hiveHeading)) {
            if (Double.isFinite(maintainThisSavedHeading)) {
                maintainThisSavedHeading = heading;
            }
            hiveHeading = Double.NaN;
        }
    }

    private double getHiveAimOffset() {
        if (hiveAimPoint == HiveTarget.AimPoint.LEFT) {
            return leftShootingOffset;
        }
        if (hiveAimPoint == HiveTarget.AimPoint.RIGHT) {
            return rightShootingOffset;
        }
        return 0;
    }

    private double getDriveHeading(LaunchState launchState) {
        if (hiveLock && launchState != LaunchState.IDLE) {
            maintainThisSavedHeading = maintainThisSavedHeadingWhileShooting;
            hiveHeading = Double.NaN;
            return maintainThisSavedHeadingWhileShooting;
        }
        if (hiveLock && Double.isFinite(hiveHeading)) {
            return hiveHeading;
        }
        return maintainThisSavedHeading;
    }

    private double calculateTurnPower(double turnStick, boolean manualTurn, double headingError, double turnRate) {
        if (manualTurn) {
            return turnStick;
        }
        if (!Double.isFinite(headingError) || !Double.isFinite(turnRate)) {
            return 0;
        }

        double limit = Range.clip(maxTurnPower, 0, 1);
        return Range.clip(-kp * headingError + kd * turnRate, -limit, limit);
    }

    private void displayHiveTelemetry(Telemetry telemetry) {
        if (!hiveLock) {
            telemetry.addData("Hive lock", "Off");
        }
    }

    private boolean isNewTagFrame(LLResult frame) {
        if (frame == null) {
            return false;
        }

        if (!frame.isValid()) {
            return false;
        }

        double timestamp = frame.getTimestamp();
        if (!Double.isFinite(timestamp)) {
            return false;
        }

        if (timestamp <= 0) {
            return false;
        }

        if (frame.getStaleness() > 150) { // 7fps
            return false;
        }

        long nowMs = System.nanoTime() / 1_000_000L;
        if (timestamp != lastTagFrame) {
            lastTagFrame = timestamp;
            lastTagFrameMs = nowMs;
        }

        boolean oldFrame = nowMs - lastTagFrameMs > 150;
        if (oldFrame) {
            return false;
        }

        return true;
    }

    @Override
    public void telemetryFeeder(Telemetry telemetry, TelemetryPacket packet) {
        double feederPower = robot.feeder.getPower();
        telemetry.addData("feeder Power", feederPower);
        packet.put("feeder Power", feederPower);

        double gatePos = robot.feeder.getGatePos();
        telemetry.addData("Gate Pos", gatePos);
        packet.put("Gate Pos", gatePos);
    }

    public void telemetryShooting(Telemetry telemetry, TelemetryPacket packet) {
        LLResult frame = robot.vision.getLatestResult();

        double distanceToTag = robot.getDistanceToVisibleTag(frame);
        telemetry.addData("Distance to Tag", distanceToTag);
        packet.put("Distance to Tag", distanceToTag);

        double podsDistance = robot.getDistanceFromTagPODS();
        telemetry.addData("Distance to Tag PODS", podsDistance);
        packet.put("Distance to Tag PODS", podsDistance);

        if (frame == null) {
            return;
        }

        double tagX = robot.getCameraTagX();
        telemetry.addData("TagX", tagX);
        packet.put("TagX", tagX);

        double tagY = robot.getCameraTagY();
        telemetry.addData("TagY", tagY);
        packet.put("TagY", tagY);
    }

    private static final class HiveTarget {
        private static final double[] TAG_OFFSETS = {-6.5, -2.75, 2.75, 6.5};

        enum AimPoint {
            LEFT(-3.25), CENTER(0), RIGHT(3.25);

            final double inchesFromCenter;

            AimPoint(double inchesFromCenter) {
                this.inchesFromCenter = inchesFromCenter;
            }
        }

        private final double distanceDifferenceInches;
        private final double[] angles;

        private HiveTarget(double distanceDifferenceInches, double[] angles) {
            this.distanceDifferenceInches = distanceDifferenceInches;
            this.angles = angles;
        }

        static HiveTarget find(List<FiducialResult> tags, boolean blue) {
            if (tags == null) {
                return null;
            }
            int firstTag = 30;
            if (blue) {
                firstTag = 38;
            }

            HiveTarget firstCell = findCell(tags, firstTag);
            HiveTarget secondCell = findCell(tags, firstTag + TAG_OFFSETS.length);

            if (firstCell != null && secondCell != null) {
                return null;
            }
            if (firstCell != null) {
                return firstCell;
            }
            return secondCell;
        }

        private static HiveTarget findCell(List<FiducialResult> tagsDetected, int firstTag) {
            Position[] positions = new Position[TAG_OFFSETS.length];
            Position left = null;
            Position right = null;
            int leftIndex = TAG_OFFSETS.length;
            int rightIndex = -1;

            for (FiducialResult tag : tagsDetected) {
                int index = tag.getFiducialId() - firstTag;
                if (index < 0 || index >= TAG_OFFSETS.length) {
                    continue;
                }
                Pose3D pose = tag.getTargetPoseCameraSpace();
                if (pose == null) {
                    continue;
                }
                Position position = pose.getPosition();
                if (!isValidTagPosition(position)) {
                    continue;
                }
                positions[index] = position;
                if (index < leftIndex) {
                    left = position;
                    leftIndex = index;
                }
                if (index > rightIndex) {
                    right = position;
                    rightIndex = index;
                }
            }

            if (leftIndex >= rightIndex || right.x <= left.x) {
                return null;
            }

            double leftOffset = TAG_OFFSETS[leftIndex];
            double tagSpacing = TAG_OFFSETS[rightIndex] - leftOffset;
            double xPerInch = (right.x - left.x) / tagSpacing;
            double yPerInch = (right.y - left.y) / tagSpacing;
            double zPerInch = (right.z - left.z) / tagSpacing;
            double centerX = left.x - leftOffset * xPerInch;
            double centerY = left.y - leftOffset * yPerInch;
            double centerZ = left.z - leftOffset * zPerInch;

            double halfWidth = TAG_OFFSETS[TAG_OFFSETS.length - 1];
            double leftDistance = calculateCornerDistance(centerX - halfWidth * xPerInch, centerY - halfWidth * yPerInch, centerZ - halfWidth * zPerInch);
            double rightDistance = calculateCornerDistance(centerX + halfWidth * xPerInch, centerY + halfWidth * yPerInch, centerZ + halfWidth * zPerInch);
            double distanceDifference = left.unit.toInches(rightDistance - leftDistance);

            double[] angles = calculateAimAngles(positions, centerX, centerZ, xPerInch, zPerInch);
            if (angles == null) {
                return null;
            }
            return new HiveTarget(distanceDifference, angles);
        }

        private static boolean isValidTagPosition(Position position) {
            return Double.isFinite(position.x) && Double.isFinite(position.y) && Double.isFinite(position.z) && position.z > 0;
        }

        private static double calculateCornerDistance(double x, double y, double z) {
            return Math.hypot(Math.hypot(x, y), z);
        }

        private static double[] calculateAimAngles(Position[] positions, double centerX, double centerZ, double xPerInch, double zPerInch) {
            AimPoint[] aimPoints = AimPoint.values();
            double[] angles = new double[aimPoints.length];

            for (AimPoint aim : aimPoints) {
                Position innerTag = null;
                if (aim == AimPoint.LEFT) {
                    innerTag = positions[1];
                } else if (aim == AimPoint.RIGHT) {
                    innerTag = positions[2];
                }

                double aimX;
                double aimZ;
                if (innerTag != null) {
                    aimX = innerTag.x;
                    aimZ = innerTag.z;
                } else {
                    aimX = centerX + aim.inchesFromCenter * xPerInch;
                    aimZ = centerZ + aim.inchesFromCenter * zPerInch;
                }

                if (aimZ <= 0) {
                    return null;
                }
                angles[aim.ordinal()] = Math.toDegrees(Math.atan2(aimX, aimZ));
            }
            return angles;
        }

        double angleTo(AimPoint aimPoint) {
            return angles[aimPoint.ordinal()];
        }

        AimPoint chooseAimPoint(AimPoint previous, double cornerDifference) {
            double difference = distanceDifferenceInches;
            double returnToCenter = cornerDifference * 2 / 3;
            if (difference > cornerDifference || (previous == AimPoint.LEFT && difference > returnToCenter)) {
                return AimPoint.LEFT;
            }
            if (difference < -cornerDifference || (previous == AimPoint.RIGHT && difference < -returnToCenter)) {
                return AimPoint.RIGHT;
            }
            return AimPoint.CENTER;
        }
    }
}

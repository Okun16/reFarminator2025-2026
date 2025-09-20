package com.example.meepmeep;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

public class MotifGPP {
    private static final Pose2d START_POSE = new Pose2d(-50, 50, Math.toRadians(216));
    private static final Pose2d OBSERVATION_POSE = new Pose2d(-33, 20, Math.toRadians(207));
    private static final Pose2d SCORING_POSE = new Pose2d(-47, 47, Math.toRadians(133));
    private static final Pose2d TO_PATH_POSE = new Pose2d(-12, 20, Math.toRadians(90));
    private static final Pose2d TO_PATH_POSE_TWO = new Pose2d(25, 20, Math.toRadians(90));
    private static final Pose2d PRE_COLLECT_POSE = new Pose2d(36, 20, Math.toRadians(90));
    private static final Pose2d COLLECT_POSE = new Pose2d(36, 52, Math.toRadians(90));
    private static final Pose2d PARKING_POSE = new Pose2d(-60, 12, Math.toRadians(90));
    private static final Pose2d PARKING_POSE_TMP = new Pose2d(-60.1, 12, Math.toRadians(90));

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(500);

        RoadRunnerBotEntity robot = new DefaultBotBuilder(meepMeep)
                .setConstraints(100, 100, Math.toRadians(720), Math.toRadians(720), 18)
                .build();
        robot.setDimensions(18, 18);

        // Build a single trajectory sequence
        Action fullTrajectory = robot.getDrive()
                .actionBuilder(START_POSE)
                .waitSeconds(1)
                .strafeToLinearHeading(OBSERVATION_POSE.position, OBSERVATION_POSE.heading)
                .waitSeconds(1)
                .strafeToLinearHeading(SCORING_POSE.position, SCORING_POSE.heading)
                .waitSeconds(1)
                .strafeToLinearHeading(TO_PATH_POSE.position, TO_PATH_POSE.heading)
                .waitSeconds(1)
                .strafeToLinearHeading(PRE_COLLECT_POSE.position, PRE_COLLECT_POSE.heading)
                .waitSeconds(1)
                .strafeToLinearHeading(COLLECT_POSE.position, COLLECT_POSE.heading)
                .waitSeconds(1) // moving to original parking pos TBD
                .strafeToLinearHeading(TO_PATH_POSE_TWO.position, TO_PATH_POSE_TWO.heading)
                .waitSeconds(1)
                .strafeToLinearHeading(TO_PATH_POSE.position, TO_PATH_POSE.heading)
                .waitSeconds(1)
                .strafeToLinearHeading(SCORING_POSE.position, SCORING_POSE.heading)
                .waitSeconds(1)
                //.strafeToLinearHeading(PARKING_POSE.position, PARKING_POSE.heading)
                //.waitSeconds(3)
                .strafeToLinearHeading(PARKING_POSE_TMP.position, PARKING_POSE_TMP.heading)

                .build();

        robot.runAction(fullTrajectory);

        meepMeep.setBackground(MeepMeep.Background.FIELD_DECODE_JUICE_DARK)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(robot)
                .start();
    }
}
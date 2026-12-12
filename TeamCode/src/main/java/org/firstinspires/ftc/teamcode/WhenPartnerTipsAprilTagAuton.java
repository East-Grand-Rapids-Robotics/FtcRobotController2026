package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/*
 * Same routine as WhenPartenerCanTipAuton, but instead of sleeping a fixed 3 seconds
 * for our partner, it waits until the camera sees OUR alliance's hive tipped up.
 * If the hive doesn't show up before TAG_WAIT_TIMEOUT_MS, it skips shooting and parks.
 *
 * On the Driver Station pick "PartnerTips AprilTag RED" or "PartnerTips AprilTag BLUE"
 * (WhenPartnerTipsAprilTagAutonRED / ...BLUE). They only set the alliance, so the other
 * alliance's hive (which is up from the start) is ignored.
 * Make changes here, not in those two files, so both colors stay the same.
 */
public abstract class WhenPartnerTipsAprilTagAuton extends LinearOpMode {

    // Waiting for our hive. Tune on the field.
    private static final int TAG_WAIT_TIMEOUT_MS = 10000;      // give up and park after this long
    private static final int TAG_POLL_INTERVAL_MS = 50;        // sleep between camera checks
    private static final int REQUIRED_CONSECUTIVE_FRAMES = 3;  // checks in a row that must see the hive

    private final Alliance alliance;

    DcMotor bl;
    DcMotor br;
    DcMotor fl;
    DcMotor fr;
    DcMotor shootLpollen;
    Servo openpollen;
    Servo flowerpick;
    Servo pollenblock;
    DcMotor intake;
    DcMotor[] motors;

    protected WhenPartnerTipsAprilTagAuton(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void runOpMode() {
        bl = hardwareMap.get(DcMotor.class, "bl");
        br = hardwareMap.get(DcMotor.class, "br");
        fl = hardwareMap.get(DcMotor.class, "fl");
        fr = hardwareMap.get(DcMotor.class, "fr");
        flowerpick = hardwareMap.get(Servo.class, "flowerpick");
        pollenblock = hardwareMap.get(Servo.class, "pollenblock");
        openpollen = hardwareMap.get(Servo.class, "open pollen");
        shootLpollen = hardwareMap.get(DcMotor.class, "shoot L pollen");
        intake = hardwareMap.get(DcMotor.class, "intake");
        fl.setDirection(DcMotor.Direction.REVERSE);
        bl.setDirection(DcMotor.Direction.REVERSE);

        motors = new DcMotor[] {bl, br, fl, fr};

        // Start the camera during init so it is already streaming when the match starts.
        AprilTagDetector tags = new AprilTagDetector(hardwareMap);
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Status", "Camera started, waiting for start");
        telemetry.update();

        waitForStart();
        pollenblock.setPosition(0.25);
        ((DcMotorEx) shootLpollen).setVelocity(2010);
        openpollen.setPosition(0.55);
        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        flowerpick.setPosition(0);
        waitForDrive();

        boolean hiveSeen = waitForOurHive(tags);
        tags.close();

        if (hiveSeen) {
            shootAndCycle();
        } else {
            park();
        }
    }

    /**
     * Polls the camera until our hive is seen in REQUIRED_CONSECUTIVE_FRAMES checks in a row,
     * or until TAG_WAIT_TIMEOUT_MS runs out. Returns true if the hive was seen.
     * Needing several checks in a row guards against a one-frame false detection and gives
     * the hive time to finish tipping into place.
     */
    private boolean waitForOurHive(AprilTagDetector tags) {
        int maxPolls = TAG_WAIT_TIMEOUT_MS / TAG_POLL_INTERVAL_MS;
        int polls = 0;
        int consecutive = 0;

        while (opModeIsActive() && polls < maxPolls) {
            AprilTagClusterDetection hive = tags.getScoringCluster(alliance);
            if (hive != null) {
                consecutive++;
                if (consecutive >= REQUIRED_CONSECUTIVE_FRAMES) {
                    telemetry.addData("Hive", "%s seen at %.1f in, shooting", hive.metadata.name, hive.ftcPose.range);
                    telemetry.update();
                    return true;
                }
            } else {
                consecutive = 0;
            }

            telemetry.addData("Waiting for hive", "%s  poll %d/%d  in a row %d/%d",
                    alliance, polls, maxPolls, consecutive, REQUIRED_CONSECUTIVE_FRAMES);
            telemetry.update();
            sleep(TAG_POLL_INTERVAL_MS);
            polls++;
        }

        telemetry.addData("Hive", "not seen in %d ms, parking", TAG_WAIT_TIMEOUT_MS);
        telemetry.update();
        return false;
    }

    /** The original WhenPartenerCanTipAuton routine after its 3 second wait. */
    private void shootAndCycle() {
        //SHOOT!!!!!
        openpollen.setPosition(0.55);
        ((DcMotorEx) shootLpollen).setVelocity(2010);
        sleep(6000);
        openpollen.setPosition(0.5);
        sleep(5000);
        ((DcMotorEx) shootLpollen).setVelocity(2000);
        waitForDrive();

        driveStraight(-500, -0.5);
        waitForDrive();

        strafeLeft(0.5, 700);
        flowerpick.setPosition(1); //Change if needed
        waitForDrive();

        intake.setPower(0.5);
        driveStraight(200, 0.7);
        waitForDrive();
        intake.setPower(1);
        waitForDrive();

        openpollen.setPosition(0.5);
        sleep(2000);
        openpollen.setPosition(0.5);
        ((DcMotorEx) shootLpollen).setVelocity(2000);
        waitForDrive();
        sleep(3000);
        openpollen.setPosition(0.55);

        turnCC(0.5, 200);
        waitForDrive();
        driveStraight(-300, -0.5);
        waitForDrive();
        flowerpick.setPosition(0);
        sleep(1000);
        strafeLeft(1, 1800);
        waitForDrive();
        pollenblock.setPosition(0);
        sleep(2000);
    }

    /** No hive seen: skip all shooting and intake, and drive the same path to the same end spot. */
    private void park() {
        ((DcMotorEx) shootLpollen).setVelocity(0);

        driveStraight(-500, -0.5);
        waitForDrive();
        strafeLeft(0.5, 700);
        waitForDrive();
        turnCC(0.5, 200);
        driveStraight(-300, -0.5);
        waitForDrive();
        strafeLeft(1, 1800);
        waitForDrive();
        pollenblock.setPosition(0);
        sleep(2000);
    }

    /** Waits until the drive motors reach their targets (or the OpMode stops). */
    private void waitForDrive() {
        while (opModeIsActive() && motors[0].isBusy()) {
            telemetry.addData("Current", motors[0].getCurrentPosition());
            telemetry.update();
        }
    }

    /**
     * Drives straight by delta ticks from motors[0]'s current position, like the original
     * auton: every motor gets the same absolute target. 24 inches = about 1000 ticks.
     */
    private void driveStraight(int delta, double power) {
        int target = motors[0].getCurrentPosition() + delta;
        for (DcMotor motor : motors) {
            motor.setTargetPosition(target);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setPower(power);
        }
    }

    // The helpers below are copied unchanged from WhenPartenerCanTipAuton. They set targets
    // but not the run mode, so they rely on an earlier driveStraight() having already put
    // the motors in RUN_TO_POSITION.

    private void turnCC(double power, int target_delta) {
        //CC=Counter Clockwise
        fl.setPower((-power));
        fr.setPower(power);
        bl.setPower((-power));
        br.setPower(power);

        fl.setTargetPosition(fl.getCurrentPosition() - target_delta);
        fr.setTargetPosition(fr.getCurrentPosition() + target_delta);
        bl.setTargetPosition(bl.getCurrentPosition() - target_delta);
        br.setTargetPosition(br.getCurrentPosition() + target_delta);
    }

    private void strafeLeft(double power, int target_delta) {
        fl.setPower(power);
        fr.setPower((power));
        bl.setPower(power);
        br.setPower((power));

        fl.setTargetPosition(fl.getCurrentPosition() - target_delta);
        fr.setTargetPosition(fr.getCurrentPosition() + target_delta);
        bl.setTargetPosition(bl.getCurrentPosition() + target_delta);
        br.setTargetPosition(br.getCurrentPosition() - target_delta);
    }
}

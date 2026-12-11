package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/*
 * The team's TeleOp. All the driving code lives here, but this class has no @TeleOp label,
 * so it doesn't appear on the Driver Station by itself. Pick "24371MovementRED" or
 * "24371MovementBLUE" instead (Movement24371RED / Movement24371BLUE). They only set the
 * alliance, so auto-aim targets our own hive and never the other alliance's.
 * Make changes here, not in those two files, so both colors stay the same.
 */
public abstract class Movement24371 extends LinearOpMode {

  private final Alliance alliance;

  protected Movement24371(Alliance alliance) {
    this.alliance = alliance;
  }

  // Auto-align to a scoring hive while gamepad 1 holds dpad down.
  // Tune these on the robot. If it overshoots and wobbles, lower ALIGN_GAIN or ALIGN_MAX_TURN.
  // If it stops short and creeps, raise ALIGN_MIN_TURN.
  private static final double ALIGN_GAIN = 0.02;            // turn power per degree of bearing
  private static final double ALIGN_MAX_TURN = 0.25;        // slow turn
  private static final double ALIGN_MIN_TURN = 0.08;        // enough power to actually move the robot
  private static final double ALIGN_TOLERANCE_DEG = 1.5;    // "on center" when bearing is within this

  
  private static final double RANGE_TARGET = 63.2; // TODO Tune this to the shootings in the units of measure that FTC.pose.range gives
  private static final double RANGE_TOLERANCE = 1; // TODO Tune this to the shootings in the units of measure that FTC.pose.range gives

  private static final double RANGE_GAIN = 0.03;            // TODO Tune this to achieve move smoothness on range
  private AprilTagDetector tags;
  private boolean aligned = false;

  private boolean in_range = false;

  private Servo necteropen;
  private Servo openpollen;
  private Servo  flowerpick;
  private Servo pollenblock;
  private DcMotor bl;
  private DcMotor fl;
  private DcMotor intake;
  private DcMotor shootLpollen;
  private DcMotor shootRnectar;
  private CRServo rollerL;
  private CRServo rollerR;
  private DcMotor br;
  private DcMotor fr;

  /**
   * This sample contains the bare minimum Blocks for any regular OpMode. The 3 blue
   * Comment Blocks show where to place Initialization code (runs once, after touching the
   * DS INIT button, and before touching the DS Start arrow), Run code (runs once, after
   * touching Start), and Loop code (runs repeatedly while the OpMode is active, namely not
   * Stopped).
   */
  @Override
  public void runOpMode() {
    double motor_multiplier;

    necteropen = hardwareMap.get(Servo.class, "necter open");
    openpollen = hardwareMap.get(Servo.class, "open pollen");
    flowerpick = hardwareMap.get(Servo.class, "flowerpick");
    pollenblock = hardwareMap.get(Servo.class, "pollenblock");
    bl = hardwareMap.get(DcMotor.class, "bl");
    fl = hardwareMap.get(DcMotor.class, "fl");
    intake = hardwareMap.get(DcMotor.class, "intake");
    shootLpollen = hardwareMap.get(DcMotor.class, "shoot L pollen");
    shootRnectar = hardwareMap.get(DcMotor.class, "shoot R nectar");
    rollerL = hardwareMap.get(CRServo.class, "roller L");
    rollerR = hardwareMap.get(CRServo.class, "roller R");
    br = hardwareMap.get(DcMotor.class, "br");
    fr = hardwareMap.get(DcMotor.class, "fr");

    necteropen.setPosition(-1);
    openpollen.setPosition(1);
    bl.setDirection(DcMotor.Direction.REVERSE);
    fl.setDirection(DcMotor.Direction.REVERSE);
    intake.setDirection(DcMotor.Direction.REVERSE);
    tags = new AprilTagDetector(hardwareMap);
    // Put initialization blocks here.
    telemetry.addData("Alliance", alliance);
    telemetry.addData(">", "Auto-aim targets %s hives only. Wrong color? Stop and pick the other OpMode.", alliance);
    telemetry.update();
    waitForStart();
    motor_multiplier = 0.8;
    if (opModeIsActive()) {
      // Put run blocks here.
    }
    while (opModeIsActive()) {
      telemetry.addData("Alliance", alliance);
      telemetry.addData("T on", Double.parseDouble(JavaUtil.formatNumber(gamepad2.right_trigger, (int) shootLpollen.getPower())));
      telemetry.addData("Intake RPM", Double.parseDouble(JavaUtil.formatNumber(((DcMotorEx) intake).getVelocity(), 2)));
      telemetry.addData("Shooter rpmL", Double.parseDouble(JavaUtil.formatNumber(((DcMotorEx) shootLpollen).getVelocity(), 2)));
      telemetry.addData("Shooter rpmR", Double.parseDouble(JavaUtil.formatNumber(((DcMotorEx) shootRnectar).getVelocity(), 2)));
      telemetry.addData("LSY", Double.parseDouble(JavaUtil.formatNumber(gamepad1.left_stick_y, 2)));
      telemetry.addData("RSX", Double.parseDouble(JavaUtil.formatNumber(gamepad1.right_stick_x, 2)));
      // Put loop blocks here.
      if (gamepad1.right_trigger == 1) {
        intake.setPower(-1);
        rollerL.setPower(1);
        rollerR.setPower(1);
      } else {
        if (gamepad1.left_trigger == 1) {
          intake.setPower(0.5);
        } else {
          intake.setPower(0);
          rollerL.setPower(0);
          rollerR.setPower(0);
        }
      }
      if (gamepad1.a) {
        pollenblock.setPosition(0.25);
      } else {
        pollenblock.setPosition(0);
      }
      if (gamepad1.b) {
        flowerpick.setPosition(1);
      } else {
        flowerpick.setPosition(0);
      }
      if (gamepad2.right_trigger == 1) {
        ((DcMotorEx) shootRnectar).setVelocity(-2050);
      } else {
        ((DcMotorEx) shootRnectar).setVelocity(-2050);
      }
      if (gamepad2.left_trigger == 1) {
        ((DcMotorEx) shootLpollen).setVelocity(2000);
      } else {
        ((DcMotorEx) shootLpollen).setVelocity(2000);
      }
      if (gamepad2.b) {
        necteropen.setPosition(0.3);
      } else {
        necteropen.setPosition(0.16);
      }
      if (gamepad2.a) {
        openpollen.setPosition(0.5);
      } else {
        openpollen.setPosition(0.55);
      }
      if (gamepad1.dpad_down) {
        alignToScoringHive();
      } else {
        if (gamepad1.dpad_up) {
          moveToRange();
        } else {
          aligned = false;
          in_range = false;
          bl.setPower(motor_multiplier * gamepad1.left_stick_x * -1 + motor_multiplier * gamepad1.right_stick_x + motor_multiplier * gamepad1.left_stick_y * -1);
          br.setPower(motor_multiplier * gamepad1.left_stick_x + motor_multiplier * gamepad1.right_stick_x * -1 + motor_multiplier * gamepad1.left_stick_y * -1);
          fl.setPower(motor_multiplier * gamepad1.left_stick_x + motor_multiplier * gamepad1.right_stick_x + motor_multiplier * gamepad1.left_stick_y * -1);
          fr.setPower(motor_multiplier * gamepad1.left_stick_x * -1 + motor_multiplier * gamepad1.right_stick_x * -1 + motor_multiplier * gamepad1.left_stick_y * -1);
        }
      }
      telemetry.update();
    }
    tags.close();
  }

  private void moveToRange() {
    AprilTagClusterDetection hive = tags.getScoringCluster(alliance);
    if (hive == null) {
      setRangePower(0);
      in_range = false;
      telemetry.addData("Range", "no scoring hive in view");
      return;
    }

    // Positive bearing means the hive is to the left, so turn counterclockwise.
    double range = hive.ftcPose.range;
    double error = range - RANGE_TARGET;
    telemetry.addData("Align", "%s  bearing %.1f deg  range %.1f in  (%d%% of tags)",
            hive.metadata.name, hive.ftcPose.bearing, hive.ftcPose.range, hive.percentClusterFound);
    if (Math.abs(error) <= RANGE_TOLERANCE) {
      setRangePower(0);
      if (!in_range) {
        gamepad1.rumble(300);
        gamepad2.rumble(300);   // tells driver 2 it's time to shoot
        in_range = true;
      }
      return;
    }
    in_range = false;
    setRangePower(Range.clip(-error * RANGE_GAIN,-0.5,0.5));
  }

  private void setRangePower(double power) {
    fl.setPower(power);
    bl.setPower(power);
    fr.setPower(power);
    br.setPower(power);
  }

  /**
   * One loop of turning toward the closest scoring hive. Stops the drive if no hive is
   * visible, and rumbles both gamepads once when the robot first gets on center.
   */
  private void alignToScoringHive() {
    AprilTagClusterDetection hive = tags.getScoringCluster(alliance);
    if (hive == null) {
      setTurnPower(0);
      aligned = false;
      telemetry.addData("Align", "no scoring hive in view");
      return;
    }

    // Positive bearing means the hive is to the left, so turn counterclockwise.
    double bearing = hive.ftcPose.bearing;
    telemetry.addData("Align", "%s  bearing %.1f deg  range %.1f in  (%d%% of tags)",
        hive.metadata.name, bearing, hive.ftcPose.range, hive.percentClusterFound);

    if (Math.abs(bearing) <= ALIGN_TOLERANCE_DEG) {
      setTurnPower(0);
      if (!aligned) {
        gamepad1.rumble(300);
        gamepad2.rumble(300);   // tells driver 2 it's time to shoot
        aligned = true;
      }
      return;
    }

    aligned = false;
    double turn = Range.clip(Math.abs(bearing) * ALIGN_GAIN, ALIGN_MIN_TURN, ALIGN_MAX_TURN);
    // In this OpMode a positive turn (right stick right) is clockwise, so a hive on the left needs negative.
    setTurnPower(bearing > 0 ? -turn : turn);
  }

  /** Spins in place. Positive is clockwise, same as pushing the right stick right. */
  private void setTurnPower(double turn) {
    fl.setPower(turn);
    bl.setPower(turn);
    fr.setPower(-turn);
    br.setPower(-turn);
  }
}

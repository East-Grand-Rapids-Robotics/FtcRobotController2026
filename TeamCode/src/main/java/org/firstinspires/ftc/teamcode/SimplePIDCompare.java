package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/*
 * Simple PIDF comparison for the right shooter ("shoot R nectar"). No balls, no controls.
 *
 *   1. Reads the default velocity PIDF coefficients from the motor and shows them.
 *   2. Runs TRIALS simulated shot bursts with the defaults.
 *   3. Sets the hard-coded NEW_P / NEW_I / NEW_D / NEW_F below.
 *   4. Runs the same shot bursts with the new coefficients.
 *   5. Shows both sets of results side by side and says which did better.
 *
 * A simulated shot works the same way as in PIDTuning: the controller is switched off and the
 * motor brakes until the wheel has lost DIP_TPS of speed, then the controller gets it back with
 * the target unchanged. Each shot is fed SHOT_INTERVAL_MS after the last one, recovered or not.
 *
 * Edit NEW_P, NEW_I, NEW_D, NEW_F, then run it from the Driver Station. Takes about 30 seconds.
 * The defaults are put back on the motor at the end.
 *
 * Graph: open FTC Dashboard (http://192.168.43.1:8080/dash while connected to the Control Hub),
 * add a Graph and pick these keys:
 *   "velocity default"  the wheel speed during the default runs
 *   "velocity new"      the wheel speed during the new-coefficient runs
 *   "target", "tolerance high", "tolerance low"  the target speed and the "recovered" band
 */
@TeleOp(name = "Simple PID Compare (right shooter)", group = "Tuning")
public class SimplePIDCompare extends LinearOpMode {

    // ---- The coefficients to try. Edit these. ----
    private static final double NEW_F = 12.0;
    private static final double NEW_P = 0.25 * NEW_F;
    private static final double NEW_I = 0.1 * NEW_P;
    private static final double NEW_D = 0.0;


    // Shooter speed from Movement24371, in encoder ticks per second. The right shooter runs
    // backwards (motor direction FORWARD, negative velocity), so the target is negative.
    private static final double TARGET_TPS = -2050;

    // Simulated shots.
    private static final int TRIALS = 3;                  // bursts per set of coefficients
    private static final int SHOTS = 3;                   // shots in one burst
    private static final double SHOT_INTERVAL_MS = 400;   // time between shots
    private static final double DIP_TPS = 150;            // speed one shot takes out of the wheel
    private static final double DIP_TIMEOUT_MS = 300;

    private static final double TOLERANCE_TPS = 40;       // "recovered" = within this of target
    private static final double SPINUP_TIMEOUT_S = 4;
    private static final double LAST_SHOT_WINDOW_MS = 1500;

    private static final double GRAPH_INTERVAL_MS = 20;   // send a Dashboard point at most this often

    private DcMotorEx shooter;
    private PIDFCoefficients defaults;
    private PIDFCoefficients newK;
    private Result defResult;   // averages with the default coefficients
    private Result newResult;   // averages with the new coefficients

    private final FtcDashboard dashboard = FtcDashboard.getInstance();
    private final ElapsedTime graphClock = new ElapsedTime();
    private String velocityKey = "velocity default";   // which line the samples go on
    private String runLabel = "";

    @Override
    public void runOpMode() {
        shooter = hardwareMap.get(DcMotorEx.class, "shoot R nectar");
        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        defaults = shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        newK = new PIDFCoefficients(NEW_P, NEW_I, NEW_D, NEW_F);

        telemetry.addData("Default", text(defaults));
        telemetry.addData("New", text(newK));
        telemetry.addLine("Press Start. Keep hands clear of the shooter.");
        telemetry.update();

        waitForStart();

        runSet(false);
        if (opModeIsActive()) runSet(true);

        shooter.setVelocity(0);
        shooter.setVelocityPIDFCoefficients(defaults.p, defaults.i, defaults.d, defaults.f);

        while (opModeIsActive()) {
            show("Done");
            sleep(200);
        }
    }

    /** Applies one set of coefficients and runs TRIALS bursts, keeping running averages. */
    private void runSet(boolean useNew) {
        PIDFCoefficients k = useNew ? newK : defaults;
        shooter.setVelocityPIDFCoefficients(k.p, k.i, k.d, k.f);
        velocityKey = useNew ? "velocity new" : "velocity default";
        Result total = new Result();
        int done = 0;
        for (int t = 1; t <= TRIALS && opModeIsActive(); t++) {
            runLabel = (useNew ? "New" : "Default") + " trial " + t + " of " + TRIALS;
            show(runLabel);
            Result r = runTrial();
            if (!opModeIsActive()) break;
            total.add(r);
            done++;
            if (useNew) newResult = total.averaged(done);
            else defResult = total.averaged(done);
        }
    }

    /** One burst: spin up from rest, then fire SHOTS simulated shots. */
    private Result runTrial() {
        Result r = new Result();
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocity(TARGET_TPS);

        // Spin-up time: until the wheel first comes within tolerance.
        ElapsedTime t = new ElapsedTime();
        r.spinUpMs = SPINUP_TIMEOUT_S * 1000;
        while (opModeIsActive() && t.seconds() < SPINUP_TIMEOUT_S) {
            if (Math.abs(sample() - TARGET_TPS) <= TOLERANCE_TPS) {
                r.spinUpMs = t.milliseconds();
                break;
            }
        }
        waitSampling(500);   // let it settle before shooting

        double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
        ElapsedTime seq = new ElapsedTime();
        for (int shot = 0; shot < SHOTS && opModeIsActive(); shot++) {
            double shotAt = shot * SHOT_INTERVAL_MS;
            double windowEnd = shotAt + (shot == SHOTS - 1 ? LAST_SHOT_WINDOW_MS : SHOT_INTERVAL_MS);
            while (opModeIsActive() && seq.milliseconds() < shotAt) sample();

            double launch = sample();
            r.launchError += Math.abs(launch - TARGET_TPS);
            lo = Math.min(lo, launch);
            hi = Math.max(hi, launch);

            // The "ball": brake with the controller off until the wheel loses DIP_TPS of speed.
            // Speeds are compared as magnitudes because the target is negative.
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter.setPower(0);
            ElapsedTime dip = new ElapsedTime();
            while (opModeIsActive() && dip.milliseconds() < DIP_TIMEOUT_MS
                    && Math.abs(sample()) > Math.abs(launch) - DIP_TPS) idle();

            // Give the wheel back to the controller and time the recovery.
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setVelocity(TARGET_TPS);
            double releasedAt = seq.milliseconds();
            double recovery = -1;
            while (opModeIsActive() && seq.milliseconds() < windowEnd) {
                double v = sample();
                r.overshoot = Math.max(r.overshoot, Math.abs(v) - Math.abs(TARGET_TPS));
                if (recovery < 0 && Math.abs(v - TARGET_TPS) <= TOLERANCE_TPS) {
                    recovery = seq.milliseconds() - releasedAt;
                }
            }
            if (recovery < 0) r.missed++;
            else r.recoveryMs += recovery;
        }
        int recovered = SHOTS - (int) r.missed;
        r.recoveryMs = recovered > 0 ? r.recoveryMs / recovered : Double.NaN;
        r.launchError /= SHOTS;
        r.launchSpread = hi - lo;

        shooter.setVelocity(0);
        waitSampling(1000);   // spin down so each trial starts from the same place
        return r;
    }

    // ---------------------------------------------------------------- Dashboard graph

    /** Reads the shooter velocity and, every GRAPH_INTERVAL_MS, sends it to the Dashboard graph. */
    private double sample() {
        double v = shooter.getVelocity();
        if (graphClock.milliseconds() >= GRAPH_INTERVAL_MS) {
            graphClock.reset();
            TelemetryPacket packet = new TelemetryPacket();
            packet.put(velocityKey, v);
            packet.put("target", TARGET_TPS);
            packet.put("tolerance high", TARGET_TPS + TOLERANCE_TPS);
            packet.put("tolerance low", TARGET_TPS - TOLERANCE_TPS);
            packet.put("run", runLabel);
            dashboard.sendTelemetryPacket(packet);
        }
        return v;
    }

    /** Like sleep(), but keeps sending velocity to the graph. */
    private void waitSampling(double ms) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < ms) {
            sample();
            idle();
        }
    }

    // ---------------------------------------------------------------- telemetry

    private void show(String status) {
        Result def = defResult, nw = newResult;
        telemetry.addData("Status", status);
        telemetry.addData("Default", text(defaults));
        telemetry.addData("New", text(newK));
        telemetry.addLine("                 default | new   (lower is better)");
        row("Launch error tps", def == null ? Double.NaN : def.launchError, nw == null ? Double.NaN : nw.launchError);
        row("Launch spread tps", def == null ? Double.NaN : def.launchSpread, nw == null ? Double.NaN : nw.launchSpread);
        row("Recovery ms", def == null ? Double.NaN : def.recoveryMs, nw == null ? Double.NaN : nw.recoveryMs);
        row("Missed recoveries", def == null ? Double.NaN : def.missed, nw == null ? Double.NaN : nw.missed);
        row("Overshoot tps", def == null ? Double.NaN : def.overshoot, nw == null ? Double.NaN : nw.overshoot);
        row("Spin-up ms", def == null ? Double.NaN : def.spinUpMs, nw == null ? Double.NaN : nw.spinUpMs);
        row("SCORE", def == null ? Double.NaN : def.score(), nw == null ? Double.NaN : nw.score());
        if (def != null && nw != null && "Done".equals(status)) {
            telemetry.addLine(nw.score() < def.score()
                    ? "NEW coefficients performed better."
                    : "DEFAULT coefficients performed better (or equal).");
        }
        telemetry.update();
    }

    private void row(String name, double a, double b) {
        telemetry.addData(name, "%s | %s", num(a), num(b));
    }

    private static String num(double v) {
        return Double.isNaN(v) ? "-" : String.format(Locale.US, "%.1f", v);
    }

    private static String text(PIDFCoefficients k) {
        return String.format(Locale.US, "P %.3f  I %.3f  D %.3f  F %.3f", k.p, k.i, k.d, k.f);
    }

    // ---------------------------------------------------------------- results

    private static class Result {
        double launchError;   // average |launch speed - target| per shot
        double launchSpread;  // fastest launch minus slowest
        double recoveryMs;    // average time back into tolerance after a shot
        double missed;        // shots that didn't recover before the next one
        double overshoot;     // highest speed above target after a shot
        double spinUpMs;

        /** One number to compare: launch consistency matters most. Lower is better. */
        double score() {
            return 2 * launchError + launchSpread + 0.5 * overshoot + 100 * missed
                    + 50 * spinUpMs / 1000.0;
        }

        void add(Result r) {
            launchError += r.launchError;
            launchSpread += r.launchSpread;
            recoveryMs += Double.isNaN(r.recoveryMs) ? 0 : r.recoveryMs;
            missed += r.missed;
            overshoot += r.overshoot;
            spinUpMs += r.spinUpMs;
        }

        Result averaged(int n) {
            Result a = new Result();
            if (n == 0) return null;
            a.launchError = launchError / n;
            a.launchSpread = launchSpread / n;
            a.recoveryMs = recoveryMs / n;
            a.missed = missed / n;
            a.overshoot = overshoot / n;
            a.spinUpMs = spinUpMs / n;
            return a;
        }
    }
}

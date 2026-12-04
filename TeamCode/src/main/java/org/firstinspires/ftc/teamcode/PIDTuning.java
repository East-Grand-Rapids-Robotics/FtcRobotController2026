package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * Automatically tunes the velocity PIDF coefficients of both shooter flywheels, without balls.
 * Press Init, then Start, and keep hands clear. There are no controls. It takes roughly
 * 10 to 15 minutes for both shooters, so start with a charged battery.
 *
 * For each shooter, in priority order:
 *   1. Baseline: run trials with the hub's default coefficients, for comparison.
 *   2. Measure F: run at full power, set F = 32767 / top speed, P = 0.1 * F, I = 0.1 * P, D = 0.
 *   3. Sweep F a little around the measured value.
 *   4. Sweep P, then I, then D. Each sweep tries several values (each one SWEEP_REPEATS times,
 *      averaged) and keeps the best one before moving on.
 *   5. Sweep P again near its value, since I and D change what the best P is.
 *   6. Final: run trials with the chosen coefficients and compare with the baseline.
 *
 * How a trial works:
 *   a. Spin the flywheel at its idle speed, then step it to the shooting speed. Times the spin-up.
 *   b. Hold the shooting speed and measure how much it wobbles (ripple).
 *   c. Simulate BALL_COUNT balls fed BALL_INTERVAL_MS apart. Each "ball" brakes the motor, with the
 *      controller switched off, until the wheel has lost DIP_TPS of speed. Then the controller gets
 *      the wheel back with the target unchanged, the way it would after a real shot. Every set of
 *      coefficients gets the same dip, so the comparison is fair.
 *   d. Combine launch speeds, recovery, overshoot, ripple and spin-up into one score. Lower is better.
 *
 * Results:
 *   Telemetry shows progress and, at the end, the best coefficients for each shooter.
 *   Every trial is also written to a CSV file on the Control Hub (path shown in telemetry), e.g.
 *     /sdcard/FIRST/PIDTuning/pid_tuning_20261203_153000.csv
 *   Copy it to a computer with:  adb pull /sdcard/FIRST/PIDTuning/
 *   Rows by row_type:
 *     default    the coefficients read from the hub before tuning
 *     measure_f  the full-power top speed and the F calculated from it
 *     trial      one trial: coefficients, battery voltage, score and every measurement
 *     candidate  the average score of one value in a sweep
 *     chosen     the value a sweep kept
 *     best       the final coefficients for a shooter, with final and baseline scores
 */
@TeleOp(name = "PID Tuning (shooters, automatic)", group = "Tuning")
public class PIDTuning extends LinearOpMode {

    // Shooter speeds from Movement24371, in encoder ticks per second.
    private static final double LEFT_IDLE = 1500;
    private static final double LEFT_TARGET = 2000;
    // Movement24371 runs the right shooter at -1500 / -2050. Here the motor is set to REVERSE,
    // so the same speeds are positive. The PIDF coefficients don't depend on direction.
    private static final double RIGHT_IDLE = 1500;
    private static final double RIGHT_TARGET = 2050;

    // Simulated ball feed. TODO Set these to match the real shooter when you can measure it.
    private static final int BALL_COUNT = 3;              // balls in one burst
    private static final double BALL_INTERVAL_MS = 400;   // time between balls reaching the wheel
    private static final double DIP_TPS = 150;            // speed one ball takes out of the wheel
    private static final double DIP_TIMEOUT_MS = 300;     // stop braking after this, even if the dip is short

    // "At target" means within this many ticks per second (2% of 2000).
    private static final double TOLERANCE_TPS = 40;
    private static final double STEADY_MS = 250;          // must stay in tolerance this long to count as settled
    private static final double SPINUP_TIMEOUT_S = 4;
    private static final double IDLE_SETTLE_TIMEOUT_S = 3;
    private static final double RIPPLE_MS = 500;
    private static final double LAST_BALL_WINDOW_MS = 1500;

    // Score weights. Everything is in ticks per second so the parts can be added up.
    // Launch speed matters most, because that is what makes shots land in the same place.
    private static final double W_LAUNCH_ERROR = 2.0;     // average distance of launch speeds from target
    private static final double W_LAUNCH_SPREAD = 1.0;    // fastest launch minus slowest launch
    private static final double W_OVERSHOOT = 0.5;
    private static final double W_RIPPLE = 2.0;           // standard deviation while holding speed
    private static final double W_SPINUP_PER_S = 50;      // one second of spin-up costs 50
    private static final double MISSED_RECOVERY_PENALTY = 100; // per ball that didn't recover before the next
    private static final double NO_SPINUP_PENALTY = 1000;

    // How many trials to average.
    private static final int SWEEP_REPEATS = 2;           // per candidate value in a sweep
    private static final int CHECK_REPEATS = 3;           // for the baseline and the final check

    // Sweep candidates, as multiples of the current value (or of P, for D).
    private static final double[] F_MULTIPLIERS = {0.85, 0.92, 1.0, 1.08, 1.15};
    private static final double[] P_MULTIPLIERS = {0.25, 0.5, 1.0, 2.0, 4.0};
    private static final double[] I_MULTIPLIERS = {0, 0.25, 0.5, 1.0, 2.0, 4.0};
    private static final double[] D_TIMES_P = {0, 0.01, 0.03, 0.1};
    private static final double[] P_REFINE_MULTIPLIERS = {0.7, 0.85, 1.0, 1.2, 1.4};

    private static final double REV_HUB_F_SCALE = 32767;  // F = 32767 / top speed on REV hubs
    private static final double MEASURE_F_SPINUP_S = 2.5;
    private static final double MEASURE_F_SAMPLE_S = 1.0;

    private static final int P = 0, I = 1, D = 2, F = 3;
    private static final String[] COEFF_NAMES = {"P", "I", "D", "F"};

    private VoltageSensor battery;
    private PrintWriter log;
    private String logPath = "(no log file)";
    private final ElapsedTime runClock = new ElapsedTime();
    private Shooter left;
    private Shooter right;
    private String progress = "";

    @Override
    public void runOpMode() {
        left = new Shooter("left", "shoot L pollen", DcMotorSimple.Direction.FORWARD, LEFT_IDLE, LEFT_TARGET);
        right = new Shooter("right", "shoot R nectar", DcMotorSimple.Direction.REVERSE, RIGHT_IDLE, RIGHT_TARGET);
        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("Automatic shooter PIDF tuning. No controls.");
        telemetry.addLine("Takes about 10-15 minutes. Use a charged battery. Keep hands clear.");
        telemetry.addData("Battery", "%.2f V", battery.getVoltage());
        telemetry.addData("Default " + left.name, coeffText(left.defaultK));
        telemetry.addData("Default " + right.name, coeffText(right.defaultK));
        telemetry.update();

        waitForStart();
        runClock.reset();
        openLog();
        logRow("default", left, "", "", "", "", left.defaultK, battery.getVoltage(), Double.NaN, null, "");
        logRow("default", right, "", "", "", "", right.defaultK, battery.getVoltage(), Double.NaN, null, "");

        for (Shooter s : new Shooter[]{left, right}) {
            if (!opModeIsActive()) break;
            tune(s);
            s.motor.setVelocity(0);
        }

        left.motor.setPower(0);
        right.motor.setPower(0);
        if (log != null) log.close();

        // Keep the results on screen until Stop is pressed.
        while (opModeIsActive()) {
            progress = "Done. Copy the best values into Movement24371.";
            showStatus(null, null);
            sleep(200);
        }
    }

    // ---------------------------------------------------------------- tuning sequence

    private void tune(Shooter s) {
        // 1. Baseline with the hub's defaults.
        s.k = s.defaultK.clone();
        s.baselineScore = averageTrials(s, "baseline", "", "", CHECK_REPEATS);
        if (!opModeIsActive()) return;
        s.summary.add(String.format(Locale.US, "baseline (defaults): score %.1f", s.baselineScore));

        // 2. Measure F, set the standard starting values for P and I.
        if (!measureF(s)) {
            s.summary.add("measure F failed. Shooter skipped.");
            return;
        }

        // 3-5. Sweep one coefficient at a time, in priority order.
        sweep(s, "sweep_F", F, scaled(s.k[F], F_MULTIPLIERS));
        sweep(s, "sweep_P", P, scaled(s.k[P], P_MULTIPLIERS));
        sweep(s, "sweep_I", I, scaled(s.k[I], I_MULTIPLIERS));
        sweep(s, "sweep_D", D, scaled(s.k[P], D_TIMES_P));
        sweep(s, "refine_P", P, scaled(s.k[P], P_REFINE_MULTIPLIERS));
        if (!opModeIsActive()) return;

        // 6. Confirm the chosen values.
        s.finalScore = averageTrials(s, "final", "", "", CHECK_REPEATS);
        if (!opModeIsActive()) return;
        s.bestK = s.k.clone();
        s.summary.add(String.format(Locale.US, "final: score %.1f (baseline %.1f)", s.finalScore, s.baselineScore));
        logRow("best", s, "final", "", "", "", s.bestK, battery.getVoltage(), s.finalScore, null,
                String.format(Locale.US, "baseline_score=%.1f", s.baselineScore));
    }

    /** Tries each candidate for one coefficient, keeps the one with the lowest average score. */
    private void sweep(Shooter s, String phase, int idx, double[] candidates) {
        if (!opModeIsActive()) return;
        double start = s.k[idx];
        double bestScore = Double.MAX_VALUE;
        double bestValue = start;
        for (int c = 0; c < candidates.length && opModeIsActive(); c++) {
            s.k[idx] = candidates[c];
            progress = String.format(Locale.US, "%s %s: value %d of %d", s.name, phase, c + 1, candidates.length);
            String candidate = fmt(candidates[c]);
            double avg = averageTrials(s, phase, COEFF_NAMES[idx], candidate, SWEEP_REPEATS);
            if (!opModeIsActive()) break;
            logRow("candidate", s, phase, COEFF_NAMES[idx], candidate, "", s.k, battery.getVoltage(), avg, null, "");
            if (avg < bestScore) {
                bestScore = avg;
                bestValue = candidates[c];
            }
        }
        s.k[idx] = bestValue;
        if (bestScore == Double.MAX_VALUE) return;   // stopped before any result
        s.summary.add(String.format(Locale.US, "%s: %s = %s, score %.1f", phase, COEFF_NAMES[idx], fmt(bestValue), bestScore));
        logRow("chosen", s, phase, COEFF_NAMES[idx], fmt(bestValue), "", s.k, battery.getVoltage(), bestScore, null, "");
    }

    /** Runs several trials with the shooter's current coefficients and returns the average score. */
    private double averageTrials(Shooter s, String phase, String coeff, String candidate, int repeats) {
        double total = 0;
        int done = 0;
        for (int rep = 1; rep <= repeats && opModeIsActive(); rep++) {
            showStatus(s, String.format(Locale.US, "%s run %d of %d", phase, rep, repeats));
            TrialResult r = runTrial(s);
            if (!opModeIsActive()) break;   // stopped mid-trial: the result is incomplete
            s.last = r;
            logRow("trial", s, phase, coeff, candidate, String.valueOf(rep), r.k, r.volts, r.score, r, "");
            total += r.score;
            done++;
        }
        return done == 0 ? Double.NaN : total / done;
    }

    private static double[] scaled(double base, double[] multipliers) {
        double[] out = new double[multipliers.length];
        for (int i = 0; i < multipliers.length; i++) out[i] = base * multipliers[i];
        return out;
    }

    // ---------------------------------------------------------------- measure F

    /** Runs at full power, measures top speed, and sets F, P and I to the standard starting values. */
    private boolean measureF(Shooter s) {
        progress = s.name + " measuring top speed at full power";
        showStatus(s, "measure F");
        DcMotorEx m = s.motor;
        double volts = battery.getVoltage();
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setPower(1.0);

        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < MEASURE_F_SPINUP_S) idle();

        double sum = 0;
        int n = 0;
        t.reset();
        while (opModeIsActive() && t.seconds() < MEASURE_F_SAMPLE_S) {
            sum += m.getVelocity();
            n++;
        }
        m.setPower(0);
        t.reset();
        while (opModeIsActive() && t.seconds() < 1.5) idle();   // let it slow down
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (!opModeIsActive() || n == 0) return false;
        double top = sum / n;
        if (top <= 0) {
            logRow("measure_f", s, "measure_F", "F", "", "", s.k, volts, Double.NaN, null,
                    "top speed " + fmt(top) + " tps: wrong motor or direction?");
            return false;
        }
        s.k[F] = REV_HUB_F_SCALE / top;
        s.k[P] = 0.1 * s.k[F];
        s.k[I] = 0.1 * s.k[P];
        s.k[D] = 0;
        s.summary.add(String.format(Locale.US, "top speed %.0f tps at %.1f V -> F = %s", top, volts, fmt(s.k[F])));
        logRow("measure_f", s, "measure_F", "F", fmt(s.k[F]), "", s.k, volts, Double.NaN, null,
                "top_speed_tps=" + fmt(top));
        return true;
    }

    // ---------------------------------------------------------------- one trial

    private TrialResult runTrial(Shooter s) {
        TrialResult r = new TrialResult(BALL_COUNT, s.k.clone(), battery.getVoltage());
        DcMotorEx m = s.motor;
        s.apply();
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // a. Settle at idle, then step to the shooting speed and time the spin-up.
        m.setVelocity(s.idle);
        waitUntilSteady(m, s.idle, IDLE_SETTLE_TIMEOUT_S);

        m.setVelocity(s.target);
        ElapsedTime t = new ElapsedTime();
        double inBandSince = -1;
        while (opModeIsActive() && t.seconds() < SPINUP_TIMEOUT_S) {
            double v = m.getVelocity();
            r.overshoot = Math.max(r.overshoot, v - s.target);
            if (Math.abs(v - s.target) <= TOLERANCE_TPS) {
                if (inBandSince < 0) inBandSince = t.milliseconds();
                if (t.milliseconds() - inBandSince >= STEADY_MS) {
                    r.spinUpMs = inBandSince;
                    break;
                }
            } else {
                inBandSince = -1;
            }
        }

        // b. Hold the speed and measure the wobble.
        double sum = 0, sumSq = 0;
        int n = 0;
        t.reset();
        while (opModeIsActive() && t.milliseconds() < RIPPLE_MS) {
            double e = m.getVelocity() - s.target;
            sum += e;
            sumSq += e * e;
            n++;
        }
        if (n > 1) {
            double mean = sum / n;
            r.steadyError = mean;
            r.ripple = Math.sqrt(Math.max(0, sumSq / n - mean * mean));
        }

        // c. Simulated balls, fed every BALL_INTERVAL_MS whether or not the wheel has recovered.
        ElapsedTime seq = new ElapsedTime();
        for (int ball = 0; ball < BALL_COUNT && opModeIsActive(); ball++) {
            double ballStart = ball * BALL_INTERVAL_MS;
            double windowEnd = (ball == BALL_COUNT - 1)
                    ? ballStart + LAST_BALL_WINDOW_MS
                    : ballStart + BALL_INTERVAL_MS;

            while (opModeIsActive() && seq.milliseconds() < ballStart) {
                r.track(m.getVelocity(), s.target);
            }
            double launch = m.getVelocity();
            r.launchSpeeds[ball] = launch;

            // The "ball": brake until the wheel has lost DIP_TPS, with the controller off.
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
            ElapsedTime dip = new ElapsedTime();
            while (opModeIsActive() && dip.milliseconds() < DIP_TIMEOUT_MS) {
                double v = m.getVelocity();
                r.track(v, s.target);
                if (v <= launch - DIP_TPS) break;
            }

            // Hand the wheel back to the velocity controller, target unchanged.
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setVelocity(s.target);
            double releasedAt = seq.milliseconds();
            while (opModeIsActive() && seq.milliseconds() < windowEnd) {
                double v = m.getVelocity();
                r.track(v, s.target);
                r.maxAmps = Math.max(r.maxAmps, m.getCurrent(CurrentUnit.AMPS));
                if (r.recoveryMs[ball] < 0 && Math.abs(v - s.target) <= TOLERANCE_TPS) {
                    r.recoveryMs[ball] = seq.milliseconds() - releasedAt;
                }
            }
        }

        m.setVelocity(s.idle);
        r.computeScore(s.target);
        return r;
    }

    private void waitUntilSteady(DcMotorEx m, double target, double timeoutS) {
        ElapsedTime t = new ElapsedTime();
        double inBandSince = -1;
        while (opModeIsActive() && t.seconds() < timeoutS) {
            if (Math.abs(m.getVelocity() - target) <= TOLERANCE_TPS) {
                if (inBandSince < 0) inBandSince = t.milliseconds();
                if (t.milliseconds() - inBandSince >= STEADY_MS) return;
            } else {
                inBandSince = -1;
            }
        }
    }

    // ---------------------------------------------------------------- log file

    private void openLog() {
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, "PIDTuning");
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("could not create " + dir);
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            File file = new File(dir, "pid_tuning_" + stamp + ".csv");
            log = new PrintWriter(new FileWriter(file));
            logPath = file.getAbsolutePath();

            StringBuilder h = new StringBuilder(
                    "row_type,time_s,shooter,idle_tps,target_tps,phase,coefficient,candidate,repeat,"
                            + "p,i,d,f,battery_v,score,spinup_ms,steady_error_tps,ripple_tps");
            for (int b = 1; b <= BALL_COUNT; b++) h.append(",launch_").append(b).append("_tps");
            for (int b = 1; b <= BALL_COUNT; b++) h.append(",recovery_").append(b).append("_ms");
            h.append(",min_speed_tps,overshoot_tps,peak_amps,note");
            log.println(h);
            log.flush();
        } catch (IOException e) {
            log = null;
            logPath = "log failed: " + e.getMessage();
        }
    }

    /** Writes one CSV row. Trial measurements are blank when r is null. */
    private void logRow(String rowType, Shooter s, String phase, String coeff, String candidate, String repeat,
                        double[] k, double volts, double score, TrialResult r, String note) {
        if (log == null) return;
        StringBuilder sb = new StringBuilder();
        sb.append(rowType).append(',').append(fmt(runClock.seconds())).append(',').append(s.name)
                .append(',').append(fmt(s.idle)).append(',').append(fmt(s.target))
                .append(',').append(phase).append(',').append(coeff).append(',').append(candidate)
                .append(',').append(repeat);
        for (double v : k) sb.append(',').append(fmt(v));
        sb.append(',').append(fmt(volts)).append(',').append(fmt(score));
        if (r != null) {
            sb.append(',').append(r.spinUpMs < 0 ? "" : fmt(r.spinUpMs))
                    .append(',').append(fmt(r.steadyError)).append(',').append(fmt(r.ripple));
            for (double v : r.launchSpeeds) sb.append(',').append(fmt(v));
            for (double ms : r.recoveryMs) sb.append(',').append(ms < 0 ? "" : fmt(ms));
            sb.append(',').append(fmt(r.minSpeed)).append(',').append(fmt(r.overshoot))
                    .append(',').append(fmt(r.maxAmps));
        } else {
            int blanks = 3 + 2 * BALL_COUNT + 3;
            for (int i = 0; i < blanks; i++) sb.append(',');
        }
        sb.append(',').append(note.replace(',', ';'));
        log.println(sb);
        log.flush();   // keep the file complete even if the OpMode is stopped
    }

    // ---------------------------------------------------------------- telemetry

    private void showStatus(Shooter active, String step) {
        telemetry.addData("Progress", progress);
        if (step != null) telemetry.addData("Step", step);
        telemetry.addData("Elapsed", "%.0f s   battery %.2f V", runClock.seconds(), battery.getVoltage());
        telemetry.addData("Log file", logPath);

        if (active != null) {
            telemetry.addData("Testing " + active.name, coeffText(active.k));
            TrialResult r = active.last;
            if (r != null) {
                telemetry.addLine("--- Last trial ---");
                telemetry.addData("Score", "%.1f (lower is better)", r.score);
                telemetry.addData("Spin-up", r.spinUpMs < 0 ? "did not settle" : String.format(Locale.US, "%.0f ms", r.spinUpMs));
                telemetry.addData("Holding", "error %.1f, wobble %.1f tps", r.steadyError, r.ripple);
                telemetry.addData("Launch speeds", r.launchSpeedsText());
                telemetry.addData("Recovery", r.recoveryText());
                telemetry.addData("Lowest / overshoot / amps", "%.0f / %.0f / %.1f", r.minSpeed, r.overshoot, r.maxAmps);
            }
        }
        for (Shooter s : new Shooter[]{left, right}) {
            if (s.summary.isEmpty()) continue;
            telemetry.addLine("--- " + s.name + " (" + s.motorName + ") ---");
            for (String line : s.summary) telemetry.addLine(line);
            if (s.bestK != null) {
                telemetry.addLine(String.format(Locale.US, "BEST %s: setVelocityPIDFCoefficients(%s, %s, %s, %s)",
                        s.name, fmt(s.bestK[P]), fmt(s.bestK[I]), fmt(s.bestK[D]), fmt(s.bestK[F])));
            }
        }
        telemetry.update();
    }

    private static String coeffText(double[] k) {
        return String.format(Locale.US, "P %s  I %s  D %s  F %s", fmt(k[P]), fmt(k[I]), fmt(k[D]), fmt(k[F]));
    }

    private static String fmt(double v) {
        if (Double.isNaN(v)) return "";
        return String.format(Locale.US, "%.4f", v);
    }

    // ---------------------------------------------------------------- data classes

    private class Shooter {
        final String name;
        final String motorName;
        final DcMotorEx motor;
        final double idle;
        final double target;
        final double[] defaultK;
        double[] k;                  // P, I, D, F being tested
        double[] bestK;              // set when tuning finishes
        double baselineScore = Double.NaN;
        double finalScore = Double.NaN;
        TrialResult last;
        final List<String> summary = new ArrayList<>();

        Shooter(String name, String motorName, DcMotorSimple.Direction direction, double idle, double target) {
            this.name = name;
            this.motorName = motorName;
            this.idle = idle;
            this.target = target;
            motor = hardwareMap.get(DcMotorEx.class, motorName);
            motor.setDirection(direction);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            PIDFCoefficients c = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            defaultK = new double[]{c.p, c.i, c.d, c.f};
            k = defaultK.clone();
        }

        void apply() {
            motor.setVelocityPIDFCoefficients(k[P], k[I], k[D], k[F]);
        }
    }

    private static class TrialResult {
        final double[] k;
        final double volts;
        final double[] launchSpeeds;
        final double[] recoveryMs;
        double spinUpMs = -1;
        double steadyError;
        double ripple;
        double minSpeed = Double.MAX_VALUE;
        double overshoot = 0;
        double maxAmps = 0;
        double score;

        TrialResult(int balls, double[] k, double volts) {
            this.k = k;
            this.volts = volts;
            launchSpeeds = new double[balls];
            recoveryMs = new double[balls];
            Arrays.fill(recoveryMs, -1);
        }

        void track(double v, double target) {
            minSpeed = Math.min(minSpeed, v);
            overshoot = Math.max(overshoot, v - target);
        }

        void computeScore(double target) {
            double errSum = 0, lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
            for (double v : launchSpeeds) {
                errSum += Math.abs(v - target);
                lo = Math.min(lo, v);
                hi = Math.max(hi, v);
            }
            int missed = 0;
            for (double ms : recoveryMs) if (ms < 0) missed++;

            score = W_LAUNCH_ERROR * errSum / launchSpeeds.length
                    + W_LAUNCH_SPREAD * (hi - lo)
                    + W_OVERSHOOT * overshoot
                    + W_RIPPLE * ripple
                    + MISSED_RECOVERY_PENALTY * missed
                    + (spinUpMs < 0 ? NO_SPINUP_PENALTY : W_SPINUP_PER_S * spinUpMs / 1000.0);
        }

        String launchSpeedsText() {
            StringBuilder sb = new StringBuilder();
            for (double v : launchSpeeds) sb.append(String.format(Locale.US, "%.0f ", v));
            return sb.toString().trim();
        }

        String recoveryText() {
            StringBuilder sb = new StringBuilder();
            for (double ms : recoveryMs) sb.append(ms < 0 ? "missed " : String.format(Locale.US, "%.0fms ", ms));
            return sb.toString().trim();
        }
    }
}

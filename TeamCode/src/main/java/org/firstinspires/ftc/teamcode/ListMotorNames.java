package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/*
 * Lists every motor in the active robot configuration, with its port, so you can check the
 * exact names to use in hardwareMap.get(...). Names must match exactly, including spaces.
 * Nothing moves. Press Init to see the list. It stays on screen until Stop.
 */
@TeleOp(name = "List Motor Names", group = "Tools")
public class ListMotorNames extends LinearOpMode {

    @Override
    public void runOpMode() {
        List<String> lines = new ArrayList<>();
        for (Map.Entry<String, DcMotor> entry : hardwareMap.dcMotor.entrySet()) {
            DcMotor motor = entry.getValue();
            // Quotes make leading or trailing spaces in a name visible.
            lines.add(String.format("\"%s\"  port %d  (%s)",
                    entry.getKey(), motor.getPortNumber(), motor.getConnectionInfo()));
        }

        while (!isStopRequested()) {
            telemetry.addData("Motors found", lines.size());
            for (String line : lines) telemetry.addLine(line);
            telemetry.update();
            sleep(500);
        }
    }
}

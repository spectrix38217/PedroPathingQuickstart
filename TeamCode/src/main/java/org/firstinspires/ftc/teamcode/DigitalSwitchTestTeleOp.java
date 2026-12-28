package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

@TeleOp(name = "Digital Switch Test", group = "Test")
public class DigitalSwitchTestTeleOp extends OpMode {

    private List<DigitalChannel> digitalChannels;
    private final Map<DigitalChannel, String> channelNames = new HashMap<>();

    @Override
    public void init() {
        // Dynamically find all DigitalChannel devices configured in the active robot profile
        digitalChannels = hardwareMap.getAll(DigitalChannel.class);
        
        for (DigitalChannel channel : digitalChannels) {
            // Get the configured names for each device
            Set<String> names = hardwareMap.getNamesOf(channel);
            String name = names.isEmpty() ? "Unknown Device" : names.iterator().next();
            channelNames.put(channel, name);

            // Ensure the channel is in INPUT mode so we can read its state
            channel.setMode(DigitalChannel.Mode.INPUT);
        }

        telemetry.addData("Status", "Initialized.");
        telemetry.addData("Found Digital Channels", digitalChannels.size());
        telemetry.update();
    }

    @Override
    public void loop() {
        telemetry.addData("Total Digital Devices Found", digitalChannels.size());
        telemetry.addLine();

        if (digitalChannels.isEmpty()) {
            telemetry.addLine("No Digital Devices configured in the hardware map!");
        } else {
            for (DigitalChannel channel : digitalChannels) {
                String name = channelNames.get(channel);
                // getState() returns boolean (true for HIGH, false for LOW)
                // We convert it to 1 or 0 for clean display as requested
                boolean state = channel.getState();
                telemetry.addData(name, state ? 1 : 0);
            }
        }

        telemetry.update();
    }
}

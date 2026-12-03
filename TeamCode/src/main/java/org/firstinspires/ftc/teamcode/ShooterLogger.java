package org.firstinspires.ftc.teamcode;

import android.util.Log;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.TimeUnit;

/**
 * Asynchronous, low-overhead CSV logger for shooter velocity, battery voltage,
 * and PID tuning parameters.
 * Pushes data records to a queue so disk I/O takes 0ms in the main loop thread.
 */
public class ShooterLogger {

    private static final String TAG = "ShooterLogger";
    private static final String LOG_DIR = "/sdcard/FIRST/shooter_logs";

    public static class Record {
        final double timestampSec;
        final double targetRpm;
        final double currentRpm;
        final double power;
        final double voltage;
        final String state;
        final double pGain;
        final double iGain;
        final double dGain;
        final double ffGain;
        final boolean atSpeed;

        public Record(double timestampSec, double targetRpm, double currentRpm,
                      double power, double voltage, String state,
                      double pGain, double iGain, double dGain, double ffGain, boolean atSpeed) {
            this.timestampSec = timestampSec;
            this.targetRpm = targetRpm;
            this.currentRpm = currentRpm;
            this.power = power;
            this.voltage = voltage;
            this.state = state;
            this.pGain = pGain;
            this.iGain = iGain;
            this.dGain = dGain;
            this.ffGain = ffGain;
            this.atSpeed = atSpeed;
        }

        public String toCsvRow() {
            return String.format(Locale.US, "%.3f,%.1f,%.1f,%.4f,%.2f,%s,%.6f,%.6f,%.6f,%.6f,%b\n",
                    timestampSec, targetRpm, currentRpm, power, voltage, state, pGain, iGain, dGain, ffGain, atSpeed);
        }
    }

    private final BlockingQueue<Record> queue = new ArrayBlockingQueue<>(5000);
    private final Thread writerThread;
    private volatile boolean running = true;
    private BufferedWriter writer;
    private File logFile;

    public ShooterLogger() {
        try {
            File dir = new File(LOG_DIR);
            if (!dir.exists()) {
                boolean created = dir.mkdirs();
                if (!created) {
                    Log.w(TAG, "Failed to create directory: " + LOG_DIR);
                }
            }

            String filename = String.format(Locale.US, "shooter_log_%d.csv", System.currentTimeMillis() / 1000);
            logFile = new File(dir, filename);
            writer = new BufferedWriter(new FileWriter(logFile));

            // Write CSV Header
            writer.write("timestamp_sec,target_rpm,current_rpm,motor_power,battery_voltage,state,p_gain,i_gain,d_gain,ff_gain,at_speed\n");
            writer.flush();
        } catch (IOException e) {
            Log.e(TAG, "Failed to initialize CSV log file", e);
        }

        writerThread = new Thread(() -> {
            while (running || !queue.isEmpty()) {
                try {
                    Record rec = queue.poll(50, TimeUnit.MILLISECONDS);
                    if (rec != null && writer != null) {
                        writer.write(rec.toCsvRow());
                    }
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                } catch (IOException e) {
                    Log.e(TAG, "Error writing CSV record", e);
                }
            }

            // Flush and close remaining buffered output when stopped
            if (writer != null) {
                try {
                    writer.flush();
                    writer.close();
                } catch (IOException e) {
                    Log.e(TAG, "Error closing CSV writer", e);
                }
            }
        });

        writerThread.setName("ShooterLoggerThread");
        writerThread.setPriority(Thread.MIN_PRIORITY);
        writerThread.start();
    }

    /**
     * Non-blocking call to queue a data record for writing.
     * Takes 0ms on the caller's thread.
     */
    public void log(double timestampSec, double targetRpm, double currentRpm,
                    double power, double voltage, String state,
                    double pGain, double iGain, double dGain, double ffGain, boolean atSpeed) {
        if (!running) return;
        Record record = new Record(timestampSec, targetRpm, currentRpm, power, voltage, state, pGain, iGain, dGain, ffGain, atSpeed);
        queue.offer(record); // offer() drops if queue is full rather than blocking
    }

    /**
     * Safely stops the writer thread and flushes remaining queue records to disk.
     */
    public void close() {
        running = false;
        try {
            writerThread.join(1000);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    public String getLogFilePath() {
        return (logFile != null) ? logFile.getAbsolutePath() : "NOT CREATED";
    }
}

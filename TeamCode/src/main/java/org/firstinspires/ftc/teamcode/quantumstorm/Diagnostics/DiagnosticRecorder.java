package org.firstinspires.ftc.teamcode.quantumstorm.Diagnostics;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.*;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicLong;

/** Bounded background disk logging. No file operations or waits on the control loop. */
public final class DiagnosticRecorder implements AutoCloseable {
    public static final String DIRECTORY = "/sdcard/FIRST/quantumstorm-logs";
    private final File directory;
    private final String session;
    private final long started = System.nanoTime();
    private final long maxBytes;
    private final int maxFiles;
    private final ArrayBlockingQueue<String> queue = new ArrayBlockingQueue<>(256);
    private final AtomicLong dropped = new AtomicLong();
    private final Thread worker;
    private volatile boolean closing;
    private volatile String error = "";
    private volatile String fileName = "starting";
    private long nextSample;
    private String lastState = "";

    public DiagnosticRecorder(String mode) {
        this(new File(DIRECTORY), mode, 5L * 1024 * 1024, 20);
    }

    // Injectable directory/limits allow real disk/rotation checks without Android or a robot.
    DiagnosticRecorder(File directory, String mode, long maxBytes, int maxFiles) {
        this.directory = directory;
        this.maxBytes = maxBytes;
        this.maxFiles = maxFiles;
        session = new SimpleDateFormat("yyyyMMdd-HHmmss-SSS", Locale.US).format(new Date())
                + "-" + mode.replaceAll("[^A-Za-z0-9_-]", "_") + "-" + Long.toHexString(started);
        worker = new Thread(this::writeLoop, "QuantumStorm diagnostics");
        worker.setDaemon(true);
        record("RobotDiag", "event=INIT mode=" + mode.replace(' ', '_') + " sampleHz=5");
        worker.start();
    }

    /** Periodic samples at 5 Hz, with immediate samples on discrete state changes. */
    public boolean due(String state) {
        long now = System.nanoTime();
        if (state.equals(lastState) && now < nextSample) return false;
        lastState = state;
        nextSample = now + 200_000_000L;
        return true;
    }

    public void record(String tag, String fields) {
        if (closing || !error.isEmpty()) return;
        String time = new SimpleDateFormat("MM-dd HH:mm:ss.SSS", Locale.US).format(new Date());
        String line = String.format(Locale.US, "%s I %s: session=%s elapsed=%.3f dropped=%d %s\n",
                time, tag, session, (System.nanoTime() - started) / 1e9, dropped.get(),
                fields.replace('\n', ' ').replace('\r', ' '));
        if (!queue.offer(line)) dropped.incrementAndGet();
    }

    public String status() {
        return error.isEmpty() ? fileName + "; dropped=" + dropped.get() : "LOG ERROR: " + error;
    }

    private void pruneBeforeNewFile() throws IOException {
        File[] files = directory.listFiles((dir, name) -> name.startsWith("qs-") && name.endsWith(".log"));
        if (files == null) throw new IOException("Cannot list " + directory);
        Arrays.sort(files, Comparator.comparingLong(File::lastModified).thenComparing(File::getName));
        for (int i = 0; i <= files.length - maxFiles; i++) {
            if (!files[i].delete()) throw new IOException("Cannot rotate " + files[i].getName());
        }
    }

    private void writeLoop() {
        BufferedOutputStream stream = null;
        long bytes = 0, lastFlush = System.nanoTime();
        int part = 0;
        try {
            if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("Cannot create " + directory);
            while (!closing || !queue.isEmpty()) {
                String line = queue.poll(200, TimeUnit.MILLISECONDS);
                if (line != null) {
                    byte[] data = line.getBytes(StandardCharsets.UTF_8);
                    if (stream == null || bytes + data.length > maxBytes) {
                        if (stream != null) { stream.close(); stream = null; }
                        pruneBeforeNewFile();
                        File file = new File(directory, String.format(Locale.US, "qs-%s-%04d.log", session, part++));
                        stream = new BufferedOutputStream(new FileOutputStream(file));
                        fileName = file.getName();
                        bytes = 0;
                    }
                    stream.write(data);
                    bytes += data.length;
                }
                if (stream != null && System.nanoTime() - lastFlush >= 1_000_000_000L) {
                    stream.flush();
                    lastFlush = System.nanoTime();
                }
            }
        } catch (IOException | InterruptedException | RuntimeException failure) {
            error = failure.toString();
        } finally {
            if (stream != null) try { stream.close(); } catch (IOException failure) { error = failure.toString(); }
        }
    }

    @Override public void close() {
        if (closing) return;
        record("RobotDiag", "event=END");
        closing = true;
        // Called only after actuators stop; bounded wait. An interrupted STOP still drains in the worker.
        try { worker.join(1000); } catch (InterruptedException stop) { Thread.currentThread().interrupt(); }
    }
}

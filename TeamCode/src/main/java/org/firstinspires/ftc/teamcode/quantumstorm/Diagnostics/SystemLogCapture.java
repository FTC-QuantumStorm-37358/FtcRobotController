package org.firstinspires.ftc.teamcode.quantumstorm.Diagnostics;

import java.io.*;
import java.util.*;

/** App-lifetime capture of every logcat buffer Android permits this app to read. */
public final class SystemLogCapture {
    private static boolean started;
    private static volatile String status = "not started";
    private SystemLogCapture() { }

    public static synchronized void start() {
        if (started) return;
        started = true;
        Thread worker = new Thread(SystemLogCapture::capture, "QuantumStorm system logs");
        worker.setDaemon(true);
        worker.start();
    }
    public static String status() { return status; }

    private static void capture() {
        Process process = null;
        BufferedOutputStream out = null;
        File dir = new File(DiagnosticRecorder.DIRECTORY, "system");
        String session = System.currentTimeMillis() + "-" + Long.toHexString(System.nanoTime());
        int part = 0;
        long bytes = 0;
        final long limit = 4L * 1024 * 1024;
        try {
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create system log directory");
            // Read stdout ourselves: killing the app closes this pipe, so no orphan file writer remains.
            process = new ProcessBuilder("/system/bin/logcat", "-b", "all", "-v", "threadtime")
                    .redirectErrorStream(true).start();
            try (InputStream input = process.getInputStream()) {
                byte[] buffer = new byte[8192];
                int count;
                while ((count = input.read(buffer)) >= 0) {
                    if (count == 0) continue;
                    if (out == null || bytes + count > limit) {
                        if (out != null) { out.close(); out = null; }
                        File[] files = dir.listFiles((d,n) -> n.startsWith("system-") && n.endsWith(".log"));
                        if (files == null) throw new IOException("Cannot list system logs");
                        Arrays.sort(files,Comparator.comparingLong(File::lastModified).thenComparing(File::getName));
                        for (int i=0;i<=files.length-25;i++) {
                            if (!files[i].delete()) throw new IOException("Cannot rotate system logs");
                        }
                        File file = new File(dir,String.format(Locale.US,"system-%s-%04d.log",session,part++));
                        out = new BufferedOutputStream(new FileOutputStream(file));
                        bytes = 0;
                    }
                    out.write(buffer,0,count);
                    out.flush(); // Background thread; retain even quiet end-of-test periods.
                    bytes += count;
                    status = "recording all available buffers";
                }
            }
            status = "logcat exited: " + process.waitFor();
        } catch (IOException | InterruptedException | RuntimeException failure) {
            status = "LOG ERROR: " + failure;
        } finally {
            if (out != null) try { out.close(); } catch (IOException ignored) { }
            if (process != null) process.destroy();
        }
    }
}

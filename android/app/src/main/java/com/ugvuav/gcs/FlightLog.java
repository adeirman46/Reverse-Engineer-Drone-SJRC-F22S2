package com.ugvuav.gcs;

import java.io.BufferedOutputStream;
import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.io.OutputStreamWriter;
import java.io.RandomAccessFile;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.zip.CRC32;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

/**
 * Flight log for the map, the same format as the ground station on the DGX Spark
 * (dgx-spark/pindad_gcs/flightlog.py) so that mapping/map.sh makes a map from either. While a video
 * records, the drone's position, height, attitude and gimbal are written down on the same clock as the
 * video frames; when the recording stops, it all goes into one zip, saved in the phone's
 * Download/Pindad UGV-UAV/Flights folder:
 *
 *   video.h265     the drone's stream as it arrived, nothing re-encoded (raw Annex-B; .h264 on drones that
 *                  send H.264). frames.csv says where each frame starts.
 *   frames.csv     one row per frame of video.h265: index, t, offset, size, key, drone_us
 *   telemetry.csv  one row per position (9D, 10 Hz), attitude (8B, 20 Hz) and gimbal (9E, 10 Hz) message
 *   events.csv     recording start and stop, photos (on the drone's SD card), gimbal moves
 *   meta.json      the drone, the start time, home, the video's codec and size, the format's version
 *   README.txt     what each file and column is
 *
 * t is seconds since the log started, on this phone's monotonic clock, for frames and telemetry alike:
 * when the frame or the message arrived from the remote.
 *
 * While recording, the files are written to the app's own folder and flushed every second. A log cut
 * short (the app closed or crashed while recording, a flat phone) is zipped and saved the next time the
 * app starts (recover()).
 *
 * Threads: onFrame() and onTelemetry() come from the USB reader, start(), stop() and event() from the
 * interface or the flight loop; the zip is made on a thread of its own.
 */
final class FlightLog {
    /** What the log needs from the app (Link), or from tools/flightlog_test. */
    interface Host {
        void log(String s);

        /** Copies a finished zip to where the pilot finds it; false: it stays here, tried again at the next start. */
        boolean publish(File zip);
    }

    static final String FORMAT = "pindad-flight-log";
    static final int VERSION = 1;
    static final String TEL_COLUMNS = "t,msg,lat,lon,alt,hs,vs,dist,roll,pitch,yaw,gimbal,gimbalPos,terrain,gpsNum,"
            + "gpsFine,hasFix,armed,flyMode,modeGps,indoor";
    static final String FRAME_COLUMNS = "index,t,offset,size,key,drone_us";
    static final String EVENT_COLUMNS = "t,event,value";
    private static final String[] FIX = {"%.0f", "%.1f", "%.2f", "%.3f", "%.4f", "%.5f", "%.6f", "%.7f"};

    private final Telemetry tel;
    private final Host host;
    private volatile File root;       // the app's folder for logs being written; null: never log
    private volatile String app = "Pindad UGV-UAV (Android)";
    volatile boolean enabled = true;
    volatile String lastZip = "";

    private volatile boolean active;
    private File dir;
    private Writer telemetry, frames, events;
    private OutputStream video;
    private long t0, t0Unix, lastFlush;
    private String codec;             // h265 or h264, from the first keyframe
    private int width, height;
    private long frameCount, offset, rows;
    private boolean codecChanged;
    private Thread packing;

    FlightLog(Telemetry tel, Host host) {
        this.tel = tel;
        this.host = host;
    }

    /** Where logs are written while recording (the app's own storage), and the app's name and version for meta.json. */
    void setFolder(File root, String app) {
        this.root = root;
        if (app != null) this.app = app;
    }

    boolean isActive() {
        return active;
    }

    // ---------------- recording ----------------

    synchronized void start() {
        File r = root;
        if (!enabled || r == null || active) return;
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File d = new File(r, "FLIGHT_" + stamp);
        for (int n = 2; d.exists() || new File(d.getPath() + ".zip").exists(); n++) {
            d = new File(r, "FLIGHT_" + stamp + "_" + n);  // two in one second: the last may still be zipping
        }
        try {
            if (!d.mkdirs()) throw new IOException("cannot make the folder");
            telemetry = open(new File(d, "telemetry.csv"), TEL_COLUMNS);
            frames = open(new File(d, "frames.csv"), FRAME_COLUMNS);
            events = open(new File(d, "events.csv"), EVENT_COLUMNS);
        } catch (IOException e) {
            closeFiles();
            host.log("Flight log off: cannot write " + d + " (" + e.getMessage() + ")");
            return;
        }
        dir = d;
        t0 = lastFlush = System.nanoTime();
        t0Unix = System.currentTimeMillis();
        video = null;
        codec = null;
        width = height = 0;
        frameCount = offset = rows = 0;
        codecChanged = false;
        active = true;
        writeEvent("record_start", "");
        try {
            writeText(new File(d, "meta.json"), meta(0));  // replaced at the end; a log cut short keeps this one
        } catch (IOException ignored) {
            // the stop writes it again
        }
        host.log("Flight log: recording position, height and attitude with the video (for maps).");
    }

    /** Ends the log; the zip is made and saved on a thread of its own. */
    synchronized void stop() {
        if (!active) return;
        writeEvent("record_stop", "");
        active = false;
        double duration = (System.nanoTime() - t0) / 1e9;
        closeFiles();
        final File work = dir;
        try {
            writeText(new File(work, "meta.json"), meta(duration));
            writeText(new File(work, "README.txt"), readme(work.getName() + ".zip"));
        } catch (IOException e) {
            host.log("Flight log: could not finish " + work.getName() + " (" + e.getMessage()
                    + "); the app tries again at its next start.");
            return;
        }
        final String summary = String.format(Locale.US, " (%d video frames, %d telemetry rows, %.0f s)",
                frameCount, rows, duration);
        packing = new Thread(() -> finish(work, summary), "flightlog-zip");
        packing.start();
    }

    /** Until the last zip is made and saved, at most timeoutMs (tests). */
    void await(long timeoutMs) throws InterruptedException {
        Thread t;
        synchronized (this) { t = packing; }
        if (t != null) t.join(timeoutMs);
    }

    /** Each compressed frame from the remote, from the first keyframe on (USB reader thread). */
    synchronized void onFrame(byte[] data, boolean key, long pts, int w, int h) {
        if (!active || codecChanged) return;
        if (video == null) {
            if (!key) return;  // a decoder can only start at a keyframe (it carries the parameter sets)
            String mime = VideoDecoder.detect(data);
            if (mime == null) return;
            codec = VideoDecoder.HEVC.equals(mime) ? "h265" : "h264";
            width = w;
            height = h;
            try {
                video = new BufferedOutputStream(new FileOutputStream(new File(dir, "video." + codec)), 1 << 18);
            } catch (IOException e) {
                host.log("Flight log: no video (" + e.getMessage() + ")");
                return;
            }
        } else if (key) {
            String mime = VideoDecoder.detect(data);
            if (mime != null && !mime.equals("h265".equals(codec) ? VideoDecoder.HEVC : VideoDecoder.AVC)) {
                codecChanged = true;  // keep the file decodable: the log keeps the first part of the video
                host.log("Flight log: the drone switched its video codec; the log's video ends here.");
                return;
            }
        }
        try {
            video.write(data);
            StringBuilder sb = new StringBuilder(64);
            sb.append(frameCount).append(',');
            fix(sb, seconds(), 4).append(',').append(offset).append(',').append(data.length).append(',')
                    .append(key ? 1 : 0).append(',').append(pts).append('\n');
            frames.write(sb.toString());
        } catch (IOException e) {
            failWrite(e);
            return;
        }
        frameCount++;
        offset += data.length;
        flushNowAndThen();
    }

    /** After each telemetry message (USB reader thread), with the drone's state right after it. */
    void onTelemetry(int id) {
        String name = id == 0x8B ? "8B" : id == 0x9D ? "9D" : id == 0x9E ? "9E" : null;
        if (name == null || !active) return;
        Telemetry d = tel;
        synchronized (this) {
            if (!active) return;
            StringBuilder sb = new StringBuilder(160);
            fix(sb, seconds(), 4).append(',').append(name).append(',');
            fix(sb, d.lat, 7).append(',');
            fix(sb, d.lon, 7).append(',');
            fix(sb, d.alt, 1).append(',');
            fix(sb, d.hs, 1).append(',');
            fix(sb, d.vs, 1).append(',').append(d.dist).append(',');
            fix(sb, d.roll, 2).append(',');
            fix(sb, d.pitch, 2).append(',');
            fix(sb, d.yaw, 2).append(',');
            sb.append(d.gimbal).append(',').append(d.gimbalPos).append(',').append(d.terrainDm).append(',')
                    .append(d.gpsNum).append(',').append(d.gpsFine).append(',').append(d.hasFix ? 1 : 0).append(',')
                    .append(d.armed).append(',').append(d.flyMode).append(',').append(d.modeGps).append(',')
                    .append(d.indoor).append('\n');
            try {
                telemetry.write(sb.toString());
            } catch (IOException e) {
                failWrite(e);
                return;
            }
            rows++;
            flushNowAndThen();
        }
    }

    /** Something the pilot did (photo, gimbal), with the time it was sent. */
    synchronized void event(String name, String value) {
        if (active) writeEvent(name, value);
    }

    // ---------------- zip and save ----------------

    private void finish(File work, String summary) {
        File zip;
        try {
            zip = pack(work);
        } catch (IOException e) {
            new File(work.getPath() + ".zip.part").delete();
            host.log("Flight log: could not make the zip (" + e.getMessage() + "); the app tries again at its next start.");
            return;
        }
        publish(zip, summary);
    }

    private void publish(File zip, String summary) {
        if (!host.publish(zip)) return;
        zip.delete();
        lastZip = zip.getName();
        host.log("Flight log saved: " + zip.getName() + summary + ". On the DGX Spark: mapping/map.sh " + zip.getName());
    }

    /**
     * Logs left behind (the app closed or crashed while recording, a zip not yet saved): zipped and saved.
     * The app calls it once at start, on a background thread.
     */
    void recover() {
        File r = root;
        File[] list = r == null ? null : r.listFiles();
        if (list == null) return;
        Arrays.sort(list);
        for (File f : list) {
            String n = f.getName();
            if (n.endsWith(".zip.part")) {
                f.delete();
                continue;
            }
            if (!n.startsWith("FLIGHT_")) continue;
            synchronized (this) {
                if (active && f.equals(dir)) continue;
            }
            if (f.isDirectory()) {
                host.log("Flight log: saving " + n + ", cut short (the app closed while it was recording).");
                try {
                    repair(f);
                    File readme = new File(f, "README.txt");
                    if (!readme.exists()) writeText(readme, readme(n + ".zip"));
                } catch (IOException e) {
                    host.log("Flight log: " + n + ": " + e.getMessage());
                }
                finish(f, " (cut short)");
            } else if (n.endsWith(".zip")) {
                publish(f, "");
            }
        }
    }

    /**
     * A log cut short: no half-written line at the end of a CSV, no frame row past the end of the video
     * (mapping/map.sh reads the frames by their offsets).
     */
    static void repair(File work) throws IOException {
        for (String n : new String[]{"telemetry.csv", "frames.csv", "events.csv"}) {
            File f = new File(work, n);
            if (!f.exists()) continue;
            try (RandomAccessFile raf = new RandomAccessFile(f, "rw")) {
                long len = raf.length(), end = len;
                while (end > 0) {
                    raf.seek(end - 1);
                    if (raf.read() == '\n') break;
                    end--;
                }
                if (end < len) raf.setLength(end);
            }
        }
        File[] vids = work.listFiles((dir, name) -> name.startsWith("video."));
        File fr = new File(work, "frames.csv");
        if (vids == null || vids.length == 0 || !fr.exists()) return;
        long size = vids[0].length();
        List<String> keep = new ArrayList<>();
        boolean cut = false;
        try (BufferedReader in = new BufferedReader(new InputStreamReader(new FileInputStream(fr), StandardCharsets.UTF_8))) {
            String line = in.readLine();
            if (line == null) return;
            keep.add(line);
            while ((line = in.readLine()) != null) {
                String[] c = line.split(",");
                try {
                    if (c.length == 6 && Long.parseLong(c[2]) + Long.parseLong(c[3]) <= size) {
                        keep.add(line);
                        continue;
                    }
                } catch (NumberFormatException ignored) {
                    // a broken row: dropped
                }
                cut = true;
            }
        }
        if (!cut) return;
        StringBuilder sb = new StringBuilder();
        for (String l : keep) sb.append(l).append('\n');
        writeText(fr, sb.toString());
    }

    /** Everything in the folder into FLIGHT_....zip next to it; then the folder goes (it is all in the zip). */
    static File pack(File work) throws IOException {
        File zip = new File(work.getPath() + ".zip"), part = new File(work.getPath() + ".zip.part");
        File[] files = work.listFiles();
        if (files == null) throw new IOException("cannot read " + work);
        Arrays.sort(files);
        byte[] buf = new byte[1 << 16];
        try (ZipOutputStream z = new ZipOutputStream(new BufferedOutputStream(new FileOutputStream(part), 1 << 16))) {
            for (File f : files) {
                if (!f.isFile()) continue;
                ZipEntry e = new ZipEntry(f.getName());
                e.setTime(f.lastModified());
                if (f.getName().startsWith("video.")) {
                    // Already compressed: stored as it is, which also keeps the zip quick to make.
                    e.setMethod(ZipEntry.STORED);
                    e.setSize(f.length());
                    e.setCompressedSize(f.length());
                    e.setCrc(crc(f, buf));
                }
                z.putNextEntry(e);
                try (InputStream in = new FileInputStream(f)) {
                    int n;
                    while ((n = in.read(buf)) > 0) z.write(buf, 0, n);
                }
                z.closeEntry();
            }
        }
        if (zip.exists() && !zip.delete()) throw new IOException("cannot replace " + zip.getName());
        if (!part.renameTo(zip)) throw new IOException("cannot rename " + part.getName());
        for (File f : files) f.delete();
        work.delete();
        return zip;
    }

    private static long crc(File f, byte[] buf) throws IOException {
        CRC32 c = new CRC32();
        try (InputStream in = new FileInputStream(f)) {
            int n;
            while ((n = in.read(buf)) > 0) c.update(buf, 0, n);
        }
        return c.getValue();
    }

    // ---------------- helpers (the lock is held) ----------------

    private double seconds() {
        return (System.nanoTime() - t0) / 1e9;
    }

    private void writeEvent(String name, String value) {
        StringBuilder sb = new StringBuilder(48);
        fix(sb, seconds(), 4).append(',').append(name).append(',').append(value).append('\n');
        try {
            events.write(sb.toString());
        } catch (IOException e) {
            failWrite(e);
        }
    }

    private void flushNowAndThen() {
        long now = System.nanoTime();
        if (now - lastFlush < 1_000_000_000L) return;
        lastFlush = now;
        try {
            if (video != null) video.flush();  // the video before the rows that point into it
            frames.flush();
            telemetry.flush();
            events.flush();
        } catch (IOException e) {
            failWrite(e);
        }
    }

    private void failWrite(IOException e) {
        if (!active) return;
        active = false;
        closeFiles();
        host.log("Flight log stopped: " + e.getMessage() + " (phone storage full?). What was logged is saved at the"
                + " app's next start.");
    }

    private void closeFiles() {
        for (java.io.Closeable c : new java.io.Closeable[]{video, frames, telemetry, events}) {
            try {
                if (c != null) c.close();
            } catch (IOException ignored) {
                // nothing more to do
            }
        }
        video = null;
        frames = telemetry = events = null;
    }

    private static Writer open(File f, String header) throws IOException {
        Writer w = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(f), StandardCharsets.UTF_8), 1 << 15);
        w.write(header);
        w.write('\n');
        return w;
    }

    static void writeText(File f, String text) throws IOException {
        try (OutputStream out = new FileOutputStream(f)) {
            out.write(text.getBytes(StandardCharsets.UTF_8));
        }
    }

    private static StringBuilder fix(StringBuilder sb, double v, int decimals) {
        return sb.append(String.format(Locale.US, FIX[decimals], v));
    }

    private String meta(double duration) {
        Telemetry d = tel;
        StringBuilder sb = new StringBuilder(1024);
        sb.append("{\n \"format\": \"").append(FORMAT).append("\",\n \"version\": ").append(VERSION).append(",\n");
        sb.append(" \"t0_unix\": ").append(String.format(Locale.US, "%.3f", t0Unix / 1000.0)).append(",\n");
        sb.append(" \"t0_local\": ");
        Telemetry.quote(sb, new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ssZ", Locale.US).format(new Date(t0Unix)));
        sb.append(",\n \"duration_s\": ").append(String.format(Locale.US, "%.2f", duration)).append(",\n");
        sb.append(" \"complete\": ").append(duration > 0).append(",\n");
        sb.append(" \"clock\": \"t = seconds since the log started, when a frame or message arrived at the phone\",\n");
        sb.append(" \"drone\": {\"link\": \"phone (USB accessory)\", \"flight_controller\": ");
        Telemetry.quote(sb, d.fcVersion);
        sb.append(", \"camera\": \"SJRC F22 S2 PRO+ (HiSi), live stream\"},\n");
        sb.append(" \"home\": ");
        if (d.hasHome) {
            sb.append(String.format(Locale.US, "{\"lat\": %.7f, \"lon\": %.7f}", d.homeLat, d.homeLon));
        } else {
            sb.append("null");
        }
        double fps = duration > 0 ? Math.round(frameCount / duration * 100) / 100.0 : 0;
        sb.append(",\n \"video\": {\"file\": ");
        if (codec != null) sb.append("\"video.").append(codec).append("\", \"codec\": \"").append(codec).append('"');
        else sb.append("null, \"codec\": null");
        sb.append(String.format(Locale.US, ", \"width\": %d, \"height\": %d, \"frames\": %d, \"fps\": %s, \"bytes\": %d},\n",
                width, height, frameCount, fps, offset));
        sb.append(" \"telemetry\": {\"file\": \"telemetry.csv\", \"rows\": ").append(rows).append(", \"columns\": [");
        String[] cols = TEL_COLUMNS.split(",");
        for (int i = 0; i < cols.length; i++) sb.append(i > 0 ? ", \"" : "\"").append(cols[i]).append('"');
        sb.append("]},\n \"ground_station\": {\"app\": ");
        Telemetry.quote(sb, app);
        sb.append("}\n}\n");
        return sb.toString();
    }

    static String readme(String zipName) {
        return "Pindad UGV - UAV flight log (format " + FORMAT + " " + VERSION + "): a video and the drone's telemetry\n"
                + "on one clock, recorded by the phone app. Make a map from it on the DGX Spark:  mapping/map.sh " + zipName + "\n"
                + "\n"
                + "t (every file): seconds since the log started, when the frame or message arrived at the phone\n"
                + "(its monotonic clock). The video arrives about 0.1-0.3 s after the telemetry of the same moment.\n"
                + "\n"
                + "video.h265       the drone's H.265 stream as it arrived, nothing re-encoded (raw Annex-B; video.h264 on\n"
                + "                 drones that send H.264). VLC plays it.\n"
                + "frames.csv       index (0 = first frame of the video), t, offset and size (bytes in the video file), key (1 =\n"
                + "                 keyframe), drone_us (the camera's own frame clock, microseconds, wraps after 71 minutes)\n"
                + "telemetry.csv    one row per message, with the drone's whole state right after it:\n"
                + "                   msg       9D position (10 Hz), 8B attitude (20 Hz), 9E gimbal (10 Hz)\n"
                + "                   lat, lon  degrees (WGS84), from the drone's GPS; 0 before the first fix (hasFix = 0)\n"
                + "                   alt       metres above the take-off point (barometer, 0.1 m steps)\n"
                + "                   hs, vs    horizontal and vertical speed, m/s\n"
                + "                   dist      metres from home\n"
                + "                   roll, pitch, yaw   degrees (yaw = compass heading, clockwise from north)\n"
                + "                   gimbal    the gimbal angle the drone reports (9E, raw)\n"
                + "                   gimbalPos the gimbal tilt position from the remote: 0 = level, steps of 9 up to 90\n"
                + "                   terrain   distance to the ground below, decimetres (65535 = none)\n"
                + "                   gpsNum, gpsFine, hasFix   satellites, the drone's \"GPS good\" flag, any fix\n"
                + "                   armed     0 motors off, 1 motors on, 2 flying\n"
                + "                   flyMode, modeGps, indoor  the drone's modes (indoor 1 = attitude mode)\n"
                + "events.csv       record_start, record_stop, photo (value = the photo's number, saved on the drone's SD card),\n"
                + "                 gimbal (value = the tilt position asked for)\n"
                + "meta.json        the drone, when the log started (t0_unix), home, the video's size and frame count\n"
                + "                 (\"complete\": false = cut short: the app closed while recording)\n";
    }
}

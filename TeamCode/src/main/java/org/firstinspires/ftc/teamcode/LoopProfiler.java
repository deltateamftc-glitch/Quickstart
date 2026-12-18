package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Locale;

/**
 * LOOP MAP (2026-12-15): measures how many milliseconds each part of an OpMode's loop takes, so we can see what
 * eats the loop speed.
 *
 * Use: call loopStart() at the top of every loop, then mark("name") right AFTER each part. The time from the previous
 * mark (or the loop start) to this one is added to that name. The time from the last mark to the next loopStart()
 * (opModeIsActive() and anything after the last mark) counts as "rest".
 *
 * Every PERIOD_S seconds it writes ONE line to the robot log (tag LoopMap), e.g.
 *   LOOPMAP loops=58 seconds=2.00 avg_ms=34.5 | odometry=8.12/11.30 | shooter=2.40/5.10 | ...
 * = in those 2 s: 58 loops, 34.5 ms per loop on average; per part: average ms per loop / the slowest single time.
 * Pull the log with adb (/sdcard/robotControllerLog.txt) and Claude makes a chart from the LOOPMAP lines.
 * shortText() gives the biggest parts for the telemetry. It costs almost nothing (only System.nanoTime()).
 */
public class LoopProfiler {
    public static final String LOG_TAG = "LoopMap";
    public static final double PERIOD_S = 2.0;   // one log line this often
    public static final int SHORT_TEXT_PARTS = 4;  // the telemetry line shows this many of the biggest parts

    private final ArrayList<String> names = new ArrayList<>();
    private final ArrayList<long[]> sums = new ArrayList<>();   // per part: {total ns, max ns}
    private long lastMarkNanos = 0;
    private long periodStartNanos = 0;
    private int loops = 0;
    private String lastShortText = "(measuring...)";
    private String lastLogLine = "";

    /** Top of every loop. */
    public void loopStart() {
        long now = System.nanoTime();
        if (periodStartNanos == 0) {
            periodStartNanos = now;
        } else if (lastMarkNanos != 0) {
            add("rest", now - lastMarkNanos);   // opModeIsActive() + anything after the last mark
        }
        lastMarkNanos = now;
        if (loops > 0 && (now - periodStartNanos) / 1e9 >= PERIOD_S) {
            report(now);
        }
        loops++;
    }

    /** Right after a part of the loop: the time since the previous mark is that part's. */
    public void mark(String name) {
        long now = System.nanoTime();
        if (lastMarkNanos != 0) {
            add(name, now - lastMarkNanos);
        }
        lastMarkNanos = now;
    }

    /** The biggest parts, for one telemetry line. */
    public String shortText() {
        return lastShortText;
    }

    /** The last full log line (also for the telemetry / Panels if wanted). */
    public String lastLogLine() {
        return lastLogLine;
    }

    private void add(String name, long nanos) {
        int i = indexOf(name);
        long[] s = sums.get(i);
        s[0] += nanos;
        s[1] = Math.max(s[1], nanos);
    }

    private int indexOf(String name) {
        for (int i = 0; i < names.size(); i++) {
            String n = names.get(i);
            if (n == name || n.equals(name)) {
                return i;
            }
        }
        names.add(name);
        sums.add(new long[2]);
        return names.size() - 1;
    }

    private void report(long now) {
        int n = loops;   // loops whose time is in the sums
        double seconds = (now - periodStartNanos) / 1e9;
        double avgLoopMs = seconds * 1000.0 / n;
        StringBuilder line = new StringBuilder(String.format(Locale.US, "LOOPMAP loops=%d seconds=%.2f avg_ms=%.2f",
                n, seconds, avgLoopMs));
        // Parts in loop order (the order they were first seen).
        for (int i = 0; i < names.size(); i++) {
            long[] s = sums.get(i);
            line.append(String.format(Locale.US, " | %s=%.2f/%.2f", names.get(i), s[0] / 1e6 / n, s[1] / 1e6));
        }
        lastLogLine = line.toString();
        RobotLog.ii(LOG_TAG, lastLogLine);

        // Telemetry: the biggest SHORT_TEXT_PARTS parts.
        ArrayList<Integer> order = new ArrayList<>();
        for (int i = 0; i < names.size(); i++) {
            order.add(i);
        }
        Collections.sort(order, (a, b) -> Long.compare(sums.get(b)[0], sums.get(a)[0]));
        StringBuilder text = new StringBuilder(String.format(Locale.US, "%.1f ms/loop:", avgLoopMs));
        for (int k = 0; k < Math.min(SHORT_TEXT_PARTS, order.size()); k++) {
            int i = order.get(k);
            text.append(String.format(Locale.US, "  %s %.1f", names.get(i), sums.get(i)[0] / 1e6 / n));
        }
        lastShortText = text.toString();

        for (long[] s : sums) {
            s[0] = 0;
            s[1] = 0;
        }
        loops = 0;
        periodStartNanos = now;
    }
}

package org.firstinspires.ftc.teamcode;

// SHOOTING FROM ANYWHERE (2026-12-31): for every place on the field, the shooter speed (rpm), the heading and the chance
// that a ball goes in, from the simulator's map (ShotMapData). Used by experimental/ShootAnywhereTeleOp.
// The map is only for the red audience-side cell. The other three are its mirror images, so red and blue can never differ.
//
// THE ONE NUMBER TO TUNE IS RPM_SCALE: the simulator thinks the wheel does not slip on the ball. If it does, EVERY rpm
// goes up by the same factor (checked in the simulator, within 0.2 %).
//
// "cell" everywhere = the same order as TagPositionFix: 0 = red audience (C3), 1 = red far (C4), 2 = blue audience (D3),
// 3 = blue far (D4). x / y = field cm, headings = field deg.
public class ShotMap {

    // Balls fall SHORT everywhere: raise it (0.02 = about 50 rpm). They fly TOO FAR everywhere: lower it.
    // Or measure it: robot still, open floor, 2450 rpm, where does the ball FIRST touch the floor, measured from where it
    // leaves the shooter? About 140 cm = 1.00 (no slip), 129 cm = 1.05, 118 cm = 1.107, 99 cm = 1.234.
    public static final double RPM_SCALE = 1.00;

    // Aim correction, deg, + = the robot faces more to the LEFT. Audience red / far blue (C3, D4), and far red / audience
    // blue (C4, D3). The map already has the full aim, so 0. (Main's old spots came out at 55 deg, like the map, and at
    // -57 for the far cell, where the map says -55: if the far cell misses to the left, try -2 there.)
    public static final double AIM_TRIM_DEG = 0;
    public static final double AIM_TRIM_FAR_DEG = 0;

    // THE SHOOTING ZONE: where at least this share of the balls goes in.
    public static final double ZONE_CHANCE = 0.85;
    public static final double LEAVE_CHANCE = 0.82;    // pushed out while shooting: only below this does it drive back
    public static final double TARGET_CHANCE = 0.90;   // from outside it drives to a point at least this good, not to the very edge

    static final double EDGE_CM = 5;

    // The robot turns on the spot, so its corners need this much room around its center (18 in robot: 32.3 cm).
    static final double TURN_ROOM_CM = 33;
    // Driving past the HIVE's legs / the flowers: the robot's center stays this far from them.
    static final double PATH_ROOM_CM = 36;

    static final double FIELD_CM = TagPositionFix.FIELD_CM;
    // Things on the field a robot can't drive into: {center x, center y, half width, half depth}, cm. Two HIVE leg rows and
    // the four flowers (the simulator's numbers, from the game manual's drawings).
    private static final double[][] OBSTACLES = {
            {125.7, 182.9, 7.0, 50.8}, {240.0, 182.9, 7.0, 50.8},
            {121.9, 357.5, 8.9, 8.3}, {357.5, 243.8, 8.3, 8.9}, {243.8, 8.3, 8.9, 8.3}, {8.3, 121.9, 8.3, 8.9}};

    private static final double[][] RPM = parse(ShotMapData.RPM);
    private static final double[][] HEADING = parse(ShotMapData.HEADING);
    private static final double[][] CHANCE = parse(ShotMapData.CHANCE);
    private static final double[][] FITS = parse(ShotMapData.FITS);

    // What to do at one place. chance 0..1. rpm / headingDeg are NaN where there is no possible shot (chance is 0 then).
    public static class Shot {
        public double rpm, headingDeg, chance;
    }

    // Loads the map (a few ms). Call it at INIT, so the first shot doesn't have to wait for it.
    public static void load() {
        at(0, 100, 100);
    }

    // The shot from (x, y) into this cell.
    public static Shot at(int cell, double x, double y) {
        double u = clip((blue(cell) ? FIELD_CM - x : x) / ShotMapData.STEP_CM);
        double v = clip((flippedY(cell) ? FIELD_CM - y : y) / ShotMapData.STEP_CM);
        int i = Math.min((int) u, ShotMapData.N - 2), j = Math.min((int) v, ShotMapData.N - 2);
        double a = u - i, b = v - j;
        // Mixes the four map points around the robot. Points with no shot count as chance 0 and don't touch rpm / heading.
        double[] w = {(1 - a) * (1 - b), a * (1 - b), (1 - a) * b, a * b};
        double sum = 0, rpm = 0, heading = 0, chance = 0, first = Double.NaN;
        for (int k = 0; k < 4; k++) {
            int jj = j + k / 2, ii = i + k % 2;
            if (w[k] > 0 && !Double.isNaN(RPM[jj][ii])) {
                sum += w[k];
                rpm += w[k] * RPM[jj][ii];
                first = Double.isNaN(first) ? HEADING[jj][ii] : first;
                heading += w[k] * (first + wrap(HEADING[jj][ii] - first));   // -179 and +179 are neighbors
                chance += w[k] * CHANCE[jj][ii] / 100;
            }
        }
        Shot s = new Shot();
        s.chance = chance;
        s.rpm = sum > 0 ? rpm / sum * RPM_SCALE : Double.NaN;
        s.headingDeg = sum > 0 ? toCell(cell, heading / sum) : Double.NaN;
        return s;
    }

    // Which cell of our HIVE to shoot into from here: the one with the better chance, else the one on this side.
    public static int chooseCell(boolean isRed, double x, double y) {
        int audience = isRed ? 0 : 2, far = isRed ? 1 : 3;
        double ca = at(audience, x, y).chance, cf = at(far, x, y).chance;
        if (Math.abs(ca - cf) > 0.05) {
            return ca > cf ? audience : far;
        }
        return y < FIELD_CM / 2 ? audience : far;
    }

    // Can the robot shoot right here: enough chance, and room to turn on the spot?
    public static boolean canShootHere(int cell, double x, double y, double minChance) {
        return at(cell, x, y).chance >= minChance && roomToTurn(cell, x, y);
    }

    // The nearest point of the shooting zone: {x, y, 1 = the straight line there is free / 0 = it is not}. null = none.
    public static double[] nearestZonePoint(int cell, double x, double y) {
        double best = Double.MAX_VALUE, bestAny = Double.MAX_VALUE;
        double[] point = null, any = null;
        for (int j = 0; j < ShotMapData.N; j++) {
            for (int i = 0; i < ShotMapData.N; i++) {
                if (CHANCE[j][i] < TARGET_CHANCE * 100) {
                    continue;
                }
                double px = i * ShotMapData.STEP_CM, py = j * ShotMapData.STEP_CM;
                px = blue(cell) ? FIELD_CM - px : px;
                py = flippedY(cell) ? FIELD_CM - py : py;
                double d = Math.hypot(px - x, py - y);
                if (d >= best || !roomToTurn(cell, px, py)) {
                    continue;
                }
                // It may stop a few cm before the point: that place must be in the zone too (the edge is steep near the HIVE).
                double before = d > EDGE_CM ? EDGE_CM / d : 0;
                if (at(cell, px + before * (x - px), py + before * (y - py)).chance < ZONE_CHANCE) {
                    continue;
                }
                if (d < bestAny) {
                    bestAny = d;
                    any = new double[]{px, py, 0};
                }
                if (lineIsFree(x, y, px, py)) {
                    best = d;
                    point = new double[]{px, py, 1};
                }
            }
        }
        return point != null ? point : any;
    }

    // Does the straight line stay clear of the HIVE legs and the flowers? A robot that starts closer to one than
    // PATH_ROOM_CM may drive away from it, just not closer. Other robots are not known.
    static boolean lineIsFree(double x1, double y1, double x2, double y2) {
        int steps = (int) Math.ceil(Math.hypot(x2 - x1, y2 - y1) / 4) + 1;
        for (double[] o : OBSTACLES) {
            double room = Math.min(PATH_ROOM_CM, Math.min(distance(o, x1, y1), distance(o, x2, y2)) - 0.5);
            for (int s = 0; s <= steps; s++) {
                double t = (double) s / steps;
                if (distance(o, x1 + t * (x2 - x1), y1 + t * (y2 - y1)) < Math.max(room, 0.1)) {
                    return false;
                }
            }
        }
        return true;
    }

    static boolean roomToTurn(int cell, double x, double y) {
        for (double[] o : OBSTACLES) {
            if (distance(o, x, y) < TURN_ROOM_CM) {
                return false;
            }
        }
        int i = (int) Math.round(clip((blue(cell) ? FIELD_CM - x : x) / ShotMapData.STEP_CM));
        int j = (int) Math.round(clip((flippedY(cell) ? FIELD_CM - y : y) / ShotMapData.STEP_CM));
        return FITS[j][i] > 0.5;
    }

    private static double distance(double[] o, double x, double y) {
        return Math.hypot(Math.max(0, Math.abs(x - o[0]) - o[2]), Math.max(0, Math.abs(y - o[1]) - o[3]));
    }

    private static boolean blue(int cell) {
        return cell >= 2;
    }

    private static boolean flippedY(int cell) {
        return cell == 1 || cell == 3;
    }

    // A heading of the map (red audience cell) -> this cell, plus the aim trim.
    private static double toCell(int cell, double h) {
        double out = flippedY(cell) ? -h : h;                  // far side: mirrored
        out = blue(cell) ? 180 - out : out;                    // blue side: mirrored the other way
        out += cell == 0 || cell == 3 ? AIM_TRIM_DEG : AIM_TRIM_FAR_DEG;
        return wrap(out);
    }

    private static double wrap(double deg) {
        return deg - 360 * Math.floor((deg + 180) / 360);      // -180 .. 180
    }

    private static double clip(double u) {
        return Math.max(0, Math.min(ShotMapData.N - 1, u));
    }

    private static double[][] parse(String[] rows) {
        double[][] t = new double[rows.length][];
        for (int j = 0; j < rows.length; j++) {
            String[] p = rows[j].split(" ");
            t[j] = new double[p.length];
            for (int i = 0; i < p.length; i++) {
                t[j][i] = p[i].equals("-") ? Double.NaN : Double.parseDouble(p[i]);
            }
        }
        return t;
    }
}

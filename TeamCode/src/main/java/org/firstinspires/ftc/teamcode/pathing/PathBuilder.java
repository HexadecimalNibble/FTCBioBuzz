package org.firstinspires.ftc.teamcode.pathing;

import java.util.ArrayList;
import java.util.List;

/** Builds the compact path description consumed during INIT. */
public final class PathBuilder {
    public enum Heading { CONSTANT, TANGENT, LINEAR, LONG_LINEAR, FACING_POINT }

    private final List<double[]> segments = new ArrayList<>();

    public PathBuilder segment(Heading heading, double a, double b, double... xy) {
        if (xy.length < 4 || xy.length > 64 || xy.length % 2 != 0) {
            throw new IllegalArgumentException("Provide 2 to 32 x/y control points");
        }
        double[] values = new double[4 + xy.length];
        values[0] = xy.length / 2;
        values[1] = heading.ordinal();
        values[2] = a;
        values[3] = b;
        System.arraycopy(xy, 0, values, 4, xy.length);
        segments.add(values);
        return this;
    }

    double[] encode() {
        int length = 0;
        for (double[] segment : segments) length = Math.addExact(length, segment.length);
        double[] result = new double[length];
        int offset = 0;
        for (double[] segment : segments) {
            System.arraycopy(segment, 0, result, offset, segment.length);
            offset += segment.length;
        }
        return result;
    }
}

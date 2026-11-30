package org.firstinspires.ftc.teamcode.sim;

/** Measured launch geometry in inches and seconds, with a horizontal cell opening. */
final class SimBallisticShot {
    private static final double GRAVITY = 9.80665 / 0.0254;
    private static final String FORMAT = "release height, elevation, horizontal speed, reference RPM, opening height";

    final double referenceSpeed;
    final double referenceRpm;
    private final double releaseHeight;
    private final double elevationTangent;
    private final double openingHeight;

    private SimBallisticShot(double releaseHeight, double elevation, double referenceSpeed,
                            double referenceRpm, double openingHeight) {
        if (!(releaseHeight > 0) || !(referenceSpeed > 0) || !(referenceRpm > 0) || !(openingHeight > 0)
                || !Double.isFinite(releaseHeight) || !Double.isFinite(referenceSpeed)
                || !Double.isFinite(referenceRpm) || !Double.isFinite(openingHeight)
                || !(Math.abs(elevation) < 90)) {
            throw new IllegalArgumentException("Invalid simBallisticShot values: " + FORMAT);
        }
        this.releaseHeight = releaseHeight;
        this.elevationTangent = Math.tan(Math.toRadians(elevation));
        this.referenceSpeed = referenceSpeed;
        this.referenceRpm = referenceRpm;
        this.openingHeight = openingHeight;
    }

    static SimBallisticShot parse(String setting) {
        if (setting.trim().isEmpty()) return null;
        String[] values = setting.split(",", -1);
        if (values.length != 5) throw new IllegalArgumentException("Expected simBallisticShot " + FORMAT);
        return new SimBallisticShot(Double.parseDouble(values[0]), Double.parseDouble(values[1]),
                Double.parseDouble(values[2]), Double.parseDouble(values[3]), Double.parseDouble(values[4]));
    }

    Flight launch(double horizontalSpeed) {
        Flight flight = new Flight(releaseHeight, horizontalSpeed * elevationTangent, openingHeight);
        if (!(horizontalSpeed > 0) || !Double.isFinite(horizontalSpeed)
                || !(flight.landingTime > 0) || !Double.isFinite(flight.landingTime)) {
            throw new IllegalArgumentException("simBallisticShot produced an invalid trajectory");
        }
        return flight;
    }

    static final class Flight {
        private final double releaseHeight;
        private final double verticalSpeed;
        final double openingTime;
        final double landingTime;

        Flight(double releaseHeight, double verticalSpeed, double openingHeight) {
            this.releaseHeight = releaseHeight;
            this.verticalSpeed = verticalSpeed;
            openingTime = descendingTime(openingHeight);
            landingTime = descendingTime(0);
        }

        private double descendingTime(double height) {
            double squaredImpactSpeed = verticalSpeed * verticalSpeed + 2 * GRAVITY * (releaseHeight - height);
            if (squaredImpactSpeed <= 0) return Double.NaN;
            return (verticalSpeed + Math.sqrt(squaredImpactSpeed)) / GRAVITY;
        }

        double heightAt(double age) {
            return Math.max(0, releaseHeight + verticalSpeed * age - GRAVITY * age * age / 2);
        }
    }
}

package frc.robot.subsystems.drive;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

public class Speed  extends ChassisSpeeds {
    private final boolean fieldRelative;

    public Speed(double x, double y, double rot, boolean fieldRelative) {
        super(x, y, rot);
        this.fieldRelative = fieldRelative;
    }

    public Speed(double x, double y, double rot) {
        this(x, y, rot, true);
    }

    public Speed(ChassisSpeeds speeds) {
        this(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond, true);
    }

    public Speed(ChassisSpeeds speeds, boolean fieldRelative) {
        this(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond, fieldRelative);
    }

    public double getX() {
        return this.vxMetersPerSecond;
    }

    public double getY() {
        return this.vyMetersPerSecond;
    }

    public double getRot() {
        return this.omegaRadiansPerSecond;
    }

    public boolean isFieldRelative() {
        return fieldRelative;
    }

    public final Speed replaceX(double x) {
        return new Speed(
            x,
            this.getY(),
            this.getRot(),
            this.fieldRelative
        );
    }

    public final Speed replaceY(double y) {
        return new Speed(
            this.getX(),
            y,
            this.getRot(),
            this.fieldRelative
        );
    }

    public final Speed replaceRot(double rot) {
        return new Speed(
            this.getX(),
            this.getY(),
            rot,
            this.fieldRelative
        );
    }

    public final Speed replaceFieldRelative(boolean fieldRelative) {
        return new Speed(
            this.getX(),
            this.getY(),
            this.getRot(),
            fieldRelative
        );
    }

    @Override
    public final Speed plus(ChassisSpeeds other) {
        return plus(new Speed(other), this.fieldRelative);
    }

    public final Speed plus(Speed other) {
        return plus(other, this.fieldRelative);
    }

    public final Speed plus(Speed other, boolean fieldRelative) {
        return new Speed(
            this.getX() + other.getX(),
            this.getY() + other.getY(),
            this.getRot() + other.getRot(),
            fieldRelative
        );
    }

    @Override
    public final Speed minus(ChassisSpeeds other) {
        return minus(new Speed(other), this.fieldRelative);
    }

    public final Speed minus(Speed other) {
        return minus(other, this.fieldRelative);
    }

    public final Speed minus(Speed other, boolean fieldRelative) {
        return new Speed(
            this.getX() - other.getX(),
            this.getY() - other.getY(),
            this.getRot() - other.getRot(),
            fieldRelative
        );
    }

    @Override
    public final Speed unaryMinus() {
        return times(-1.0, this.fieldRelative);
    }

    @Override
    public final Speed times(double scaler) {
        return times(scaler, this.fieldRelative);
    }

    public final Speed times(Speed other) {
        return times(other, this.fieldRelative);
    }

    public final Speed times(Speed other, boolean fieldRelative) {
        return times(other.getX(), other.getY(), other.getRot(), fieldRelative);
    }

    public final Speed times(double scaler, boolean fieldRelative) {
        return times(scaler, scaler, scaler, fieldRelative);
    }

    public final Speed times(double xScaler, double yScaler, double rotScaler) {
        return times(xScaler, yScaler, rotScaler, this.fieldRelative);
    }

    public final Speed times(double xScaler, double yScaler, double rotScaler, boolean fieldRelative) {
        return new Speed(
            this.getX() * xScaler,
            this.getY() * yScaler,
            this.getRot() * rotScaler,
            fieldRelative
        );
    }

    @Override
    public final Speed div(double saler) {
        return div(saler, this.fieldRelative);
    }

    public final Speed div(double saler, boolean fieldRelative) {
        return div(saler, saler, saler, fieldRelative);
    }

    public final Speed div(Speed other) {
        return div(other, this.fieldRelative);
    }

    public final Speed div(Speed other, boolean fieldRelative) {
        return div(other.getX(), other.getY(), other.getRot(), fieldRelative);
    }

    public final Speed div(double xSaler, double ySaler, double rotSaler, boolean fieldRelative) {
        return new Speed(
            this.getX() / xSaler,
            this.getY() / ySaler,
            this.getRot() / rotSaler,
            fieldRelative
        );
    }
}
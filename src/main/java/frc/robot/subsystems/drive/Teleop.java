package frc.robot.subsystems.drive;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import frc.robot.subsystems.DriveSubsystem;

public class Teleop extends DriveModifier {
    private final double deadband;
    private final Supplier<Double> x;
    private final Supplier<Double> y;
    private final Supplier<Double> rot;

    public Teleop(double daedband, Supplier<Double> x, Supplier<Double> y, Supplier<Double> rot) {
        this.deadband = daedband;
        this.x = x;
        this.y = y;
        this.rot = rot;
    }

    @Override
    public boolean shouldRun(DriveSubsystem drive) {
        return true;
    }

    private double applyDeadband(Supplier<Double> value) {        
        return MathUtil.applyDeadband(value.get(), deadband, 1.0);
    }

    @Override
    protected Speed doExecute(DriveSubsystem drive, Speed currentSpeed) {
        double x = applyDeadband(this.x);
        double y = applyDeadband(this.y);
        double rot = applyDeadband(this.rot);

        return currentSpeed.plus(new Speed(x, y, rot));
    }
}

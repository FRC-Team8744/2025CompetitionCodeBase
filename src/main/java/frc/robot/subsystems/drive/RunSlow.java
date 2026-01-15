package frc.robot.subsystems.drive;

import frc.robot.subsystems.DriveSubsystem;

/**
 * A drive modifier that reduces the speed of the robot when driving slowly.
 */
public class RunSlow extends DriveModifier {
    private final Speed factor = new Speed(0.1, 0.1, 1);

    @Override
    public boolean shouldRun(DriveSubsystem drive) {
        return drive.isDrivingSlow;
    }

    @Override
    protected SpeedBuilder doExecute(DriveSubsystem drive, SpeedBuilder currentSpeed) {
        return currentSpeed.times(factor);
    }
    
}

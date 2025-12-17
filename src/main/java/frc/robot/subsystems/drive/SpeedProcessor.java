package frc.robot.subsystems.drive;

import frc.robot.subsystems.DriveSubsystem;

public final class SpeedProcessor {
    private final DriveModifier[] modifiers;

    public SpeedProcessor(DriveModifier... modifiers) {
        this.modifiers = modifiers;
    }

    public Speed getSpeed(DriveSubsystem drive, Speed initialSpeed) {
        Speed resultSpeed = initialSpeed;

        for (DriveModifier modifier : modifiers) {
            if (modifier.shouldRun(drive)) {
                resultSpeed = modifier.execute(drive, resultSpeed);
            }
        }

        return resultSpeed;
    }
}
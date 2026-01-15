package frc.robot.subsystems.drive;

import frc.robot.subsystems.DriveSubsystem;

/**
 * Processes a series of {@link DriveModifier} instances to modify the speed
 * of a {@link DriveSubsystem}. This class applies each modifier in sequence,
 * allowing for complex drive behavior modifications.
 */
public final class SpeedProcessor {
    private final DriveModifier[] modifiers;

    /**
     * Constructs a new {@link SpeedProcessor} with the specified drive modifiers.
     *
     * @param modifiers The array of {@link DriveModifier} instances to apply.
     */
    public SpeedProcessor(DriveModifier... modifiers) {
        this.modifiers = modifiers;
    }

    /**
     * Processes the given initial speed through all applicable drive modifiers.
     *
     * @param drive The {@link DriveSubsystem} instance being modified.
     * @param initialSpeed The initial speed to be modified.
     * @return The final modified {@link Speed} after applying all modifiers.
     */
    public Speed getSpeed(DriveSubsystem drive, Speed initialSpeed) {
        SpeedBuilder resultSpeed = SpeedBuilder.from(initialSpeed);

        for (DriveModifier modifier : modifiers) {
            if (modifier.shouldRun(drive)) {
                resultSpeed = modifier.execute(drive, resultSpeed);
            }
        }

        return resultSpeed.build();
    }
}
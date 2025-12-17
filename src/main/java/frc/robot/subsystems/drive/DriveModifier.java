// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import frc.robot.subsystems.DriveSubsystem;

/** Add your docs here. */
public abstract class DriveModifier {
    private boolean firstRun = true;

    protected void initialize(DriveSubsystem drive){}

    protected abstract boolean shouldRun(DriveSubsystem drive);

    protected abstract Speed doExecute(DriveSubsystem drive, Speed currentSpeed);

    protected void cleanUp(DriveSubsystem drive){}

    public final Speed execute(DriveSubsystem drive, Speed currentSpeed) {
        Speed resultSpeed = currentSpeed == null ? new Speed(0, 0, 0) : currentSpeed;

        if(shouldRun(drive)) {
            if (firstRun) {
                initialize(drive);
                firstRun = false;
            }
            
            return doExecute(drive, resultSpeed);
        } else {
            if (!firstRun) {
                cleanUp(drive);
                firstRun = true;
            }
           
            return resultSpeed;
        }
    } 
}
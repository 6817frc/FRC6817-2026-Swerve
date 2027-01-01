package frc.robot.subsystems;

import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DebugConstants;

public class Debug extends SubsystemBase {
    private boolean useOutreachBindings = false;
    private final BooleanEntry outreachBindingsEntry;

    public Debug() {
        outreachBindingsEntry = NetworkTableInstance.getDefault().getTable("Debug").getBooleanTopic("Outreach Bindings").getEntry(false);
        outreachBindingsEntry.set(useOutreachBindings);
    }

    public DebugConstants.ControllerBindingsUpdate checkControllerBindingsUpdate() {
        boolean recieved = outreachBindingsEntry.get();
        if (recieved != useOutreachBindings) {
            useOutreachBindings = recieved;
            if (useOutreachBindings) {
                return DebugConstants.ControllerBindingsUpdate.OUTREACH;
            } else {
                return DebugConstants.ControllerBindingsUpdate.MAIN;
            }
        }
        return DebugConstants.ControllerBindingsUpdate.NONE;
    }

    @Override
    public void periodic() {
    }
}

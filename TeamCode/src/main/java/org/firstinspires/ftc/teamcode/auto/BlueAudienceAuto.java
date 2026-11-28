package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Blue - audience CELL up", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueAudienceAuto extends PollenCycleAuto {
    public BlueAudienceAuto() {
        super(Alliance.BLUE, false);
    }
}

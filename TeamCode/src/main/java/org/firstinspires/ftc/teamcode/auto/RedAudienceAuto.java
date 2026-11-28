package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Red - audience CELL up", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedAudienceAuto extends PollenCycleAuto {
    public RedAudienceAuto() {
        super(Alliance.RED, false);
    }
}

package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Blue - far CELL up", group = "Competition", preselectTeleOp = "Main TeleOp")
public class BlueFarAuto extends PollenCycleAuto {
    public BlueFarAuto() {
        super(Alliance.BLUE, true);
    }
}

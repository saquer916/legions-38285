package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Red - far CELL up", group = "Competition", preselectTeleOp = "Main TeleOp")
public class RedFarAuto extends PollenCycleAuto {
    public RedFarAuto() {
        super(Alliance.RED, true);
    }
}

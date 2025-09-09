package org.firstinspires.ftc.teamcode.resource;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.AbsoluteAnalogEncoder;

import java.util.List;

@Config
@TeleOp(name = "AxonRead")

public class LampreyRead extends CommandOpMode {
    private ElapsedTime timer;
    private double loopTime = 0;

    //BULK READ
    List<LynxModule> allHubs = null;


    private AbsoluteAnalogEncoder encoder;
    private AbsoluteAnalogEncoder encoder2;
    private AbsoluteAnalogEncoder encoder3;
    private AbsoluteAnalogEncoder encoder4;
    private double position = 0.0;
    private double position2 = 0.0;
    private double position3 = 0.0;
    private double position4 = 0.0;

    @Override
    public void initialize() {

        encoder = new AbsoluteAnalogEncoder(hardwareMap.get(AnalogInput.class, "lfe"));
        encoder2 = new AbsoluteAnalogEncoder(hardwareMap.get(AnalogInput.class, "rfe"));
        encoder3 = new AbsoluteAnalogEncoder(hardwareMap.get(AnalogInput.class, "lbe"));
        encoder4 = new AbsoluteAnalogEncoder(hardwareMap.get(AnalogInput.class, "rbe"));

        CommandScheduler.getInstance().reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        allHubs = hardwareMap.getAll(LynxModule.class);
//
//
        for(LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    @Override
    public void run() {
        super.run();
        if (timer == null) {
            timer = new ElapsedTime();
        }

        double loop = System.nanoTime();
        telemetry.addData("hz ", 1000000000 / (loop - loopTime));
        telemetry.addData("reading",Math.toDegrees(read1()));
        telemetry.addData("reading2",Math.toDegrees(read2()));
        telemetry.addData("reading",Math.toDegrees(read3()));
        telemetry.addData("reading2",Math.toDegrees(read4()));
        loopTime = loop;
        telemetry.update();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    public double read1() {
        position = encoder.getCurrentPosition();
        return position;
    }
    public double read2() {
        position2 = encoder2.getCurrentPosition();
        return position2;
    }
    public double read3() {
        position3 = encoder3.getCurrentPosition();
        return position3;
    }
    public double read4() {
        position4 = encoder4.getCurrentPosition();
        return position4;
    }
}
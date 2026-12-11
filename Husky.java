package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Husky {


    public HuskyLens Husky;

    public void init(HardwareMap hwMap){
        Husky = hwMap.get(HuskyLens.class,"HuskyLens");
        Husky.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
    }

    public void HuskyTrack (){


    }
}

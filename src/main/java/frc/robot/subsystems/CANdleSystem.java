package frc.robot.subsystems;

import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.AnimationDirectionValue;
import com.ctre.phoenix6.signals.LarsonBounceValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StatusLedWhenActiveValue;
import com.ctre.phoenix6.signals.StripTypeValue;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.SolidColor;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;

public class CANdleSystem extends SubsystemBase{

    private static final CANdle candle = new CANdle(50, Constants.CANIVORE);


    public static final int candleLed = 8;
    public static final int LedCountPerString = 30;
    public static final int ledStartStringOne = 8;
    public static final int ledStartStringTwo = 38;
    

    public CANdleSystem() {
        // var cfg = new CANdleConfiguration();
        // /* set the LED strip type and brightness */
        // cfg.LED.StripType = StripTypeValue.GRB;
        // cfg.LED.BrightnessScalar = 0.5;
        // /* disable status LED when being controlled */
        // cfg.CANdleFeatures.StatusLedWhenActive = StatusLedWhenActiveValue.Disabled;

        // candle.getConfigurator().apply(cfg);

    }

    // public void SetLowRight(RGBWColor color)
    // {
    //     LEDSegment.LowOne.setColor(color);
    //     LEDSegment.LowTwo.setColor(color);
    // }
    // public void SetLowLeft(RGBWColor color)
    // {
    //     LEDSegment.LowThree.setColor(color);
    //     LEDSegment.LowTwo_2.setColor(color);

    // }
    // public void SetMidRight(RGBWColor color)
    // {
    //     LEDSegment.MidOne.setColor(color);
    //     LEDSegment.MidTwo.setColor(color);
    // }
    // public void SetMidLeft(RGBWColor color)
    // {
    //     LEDSegment.MidThree.setColor(color);
    //     LEDSegment.MidTwo_2.setColor(color);
    // }
    // public void SetHighRight(RGBWColor color)
    // {
    //     LEDSegment.HighOne.setColor(color);
    //     LEDSegment.HighTwo.setColor(color);
    // }
    // public void SetHighLeft(RGBWColor color)
    // {
    //     LEDSegment.HighThree.setColor(color);
    //     LEDSegment.HighTwo_2.setColor(color);
    // }
    // public void setRainbow() {
    //     LEDSegment.SegmentOne.setRainbowAnimation(.25);
    //     LEDSegment.SegmentTwo.setRainbowAnimation(.25);
    //     LEDSegment.SegmentThree.setRainbowAnimation(.25);
    //     LEDSegment.SegmentFour.setRainbowAnimation(.25);

    // }
    // public void setStrobeAnimation(RGBWColor color) {
    //     LEDSegment.SegmentOne.setStrobeAnimation(color, .25);
    //     LEDSegment.SegmentTwo.setStrobeAnimation(color,.25);
    //     LEDSegment.SegmentThree.setStrobeAnimation(color,.25);
    //     LEDSegment.SegmentFour.setStrobeAnimation(color,.25);

    // }

    // public static enum LEDSegment {
    //     InternalLEDs(0, 8, 0),
    //     LowOne(8, 10, 1),
    //     MidOne(18, 10, 1),
    //     HighOne(28, 10, 1),
    //     LowTwo(38, 5, 1),
    //     MidTwo(43, 5, 1),
    //     HighTwo(48, 5, 1),
    //     LowThree(88, 10, 1),
    //     MidThree(78, 10, 1),
    //     HighThree(68, 10, 1),
    //     HighTwo_2(53, 5, 1),
    //     MidTwo_2(58, 5, 1),
    //     LowTwo_2(63, 5, 1),
    //     SegmentOne(8,30,2),
    //     SegmentTwo(3,30,3),
    //     SegmentThree(68,30,4),
    //     SegmentFour(98,30,5);

    //     //start index is what LED to start on, 0-7 are the candles onboard LEDS, beyond is the strip

    //     public final int startIndex;
    //     public final int segmentSize;
    //     public final int animationSlot;

    //     private LEDSegment(int startIndex, int segmentSize, int animationSlot) {
    //         this.startIndex = startIndex;
    //         this.segmentSize = segmentSize;
    //         this.animationSlot = animationSlot;
    //     }

    //     public void setColor(RGBWColor color) {
    //         clearAnimation();

    //         candle.setControl(new SolidColor(startIndex, startIndex+segmentSize).withColor(color));
    //     }

    //     public void fullClear() {
    //         clearAnimation();
    //         disableLEDs();
    //     }

    //     public void clearAnimation() {
    //         setColor(Constants.Candle.black);
    //     }

    //     public void disableLEDs() {
    //         setColor(Constants.Candle.black);
    //     }

    //     public void setFlowAnimation(RGBWColor color, double speed) {
    //         candle.setControl(new ColorFlowAnimation(
    //                 startIndex, startIndex+segmentSize).withDirection(AnimationDirectionValue.Forward).withColor(color).withFrameRate(speed));
    //     }

    //     public void setFadeAnimation(RGBWColor color, double speed) {
    //         candle.setControl(new SingleFadeAnimation(
    //             startIndex, segmentSize + startIndex).withColor(color).withFrameRate(speed));

    //     }

    //     public void setBandAnimation(RGBWColor color, double speed) {
    //         candle.setControl(new LarsonAnimation(startIndex, segmentSize + startIndex).withColor(color).withFrameRate(speed).withBounceMode(LarsonBounceValue.Front));
    //     }

    //     public void setStrobeAnimation(RGBWColor color, double speed) {
    //         candle.setControl(new StrobeAnimation(startIndex, startIndex + segmentSize).withColor(color).withFrameRate(speed));
    //     }

    //     public void setRainbowAnimation(double speed) {
    //         candle.setControl(new RainbowAnimation(startIndex, startIndex+segmentSize).withBrightness(1).withFrameRate(speed));
    //     }

    //     public void setFireAnimation(RGBWColor speed, double cooling) {
    //         candle.setControl(new FireAnimation(startIndex, segmentSize).withBrightness(1));

    //     }

    //     public void setDefaultLEDColors() {
    //     }       
    //}
}
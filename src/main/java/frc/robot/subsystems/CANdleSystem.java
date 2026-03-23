package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.Enable5VRailValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StatusLedWhenActiveValue;
import com.ctre.phoenix6.signals.StripTypeValue;
import com.ctre.phoenix6.signals.VBatOutputModeValue;
import frc.robot.constants.Constants;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class CANdleSystem extends SubsystemBase{

    private static final CANdle candle = new CANdle(Constants.CandleConstants.candleId, CANBus.roboRIO());


    public static final int candleLed = 8;
    public static final int LedCountPerString = 30;
    public static final int ledStartStringOne = 8;
    
    private enum AnimationType {
        None,
        ColorFlow,
        Fire,
        Larson,
        Rainbow,
        RgbFade,
        SingleFade,
        Strobe,
        Twinkle,
        TwinkleOff,
    }

    public CANdleSystem() {
        //* Configure CANdle */
        var cfg = new CANdleConfiguration();
        /* set the LED strip type and brightness */
        cfg.LED.StripType = StripTypeValue.GRB;
        cfg.LED.BrightnessScalar = 1;
        cfg.CANdleFeatures.Enable5VRail = Enable5VRailValue.Enabled;
        cfg.CANdleFeatures.VBatOutputMode = VBatOutputModeValue.Modulated;
        /* disable status LED when being controlled */
        cfg.CANdleFeatures.StatusLedWhenActive = StatusLedWhenActiveValue.Disabled;

        candle.getConfigurator().apply(cfg);
        
    }

    public void setRainbow(RGBWColor color, double speed) {
        LEDSegment.SegmentOne.setAnimation(AnimationType.Rainbow, color, speed);
    }
    public void SetSegmentOneColor(RGBWColor color)
    {
        LEDSegment.SegmentOne.setColor(color);
    }
    public static enum LEDSegment {
        InternalLEDs(0, 8, 0),
        SegmentOne(8,30,1);

        //start index is what LED to start on, 0-7 are the candles onboard LEDS, beyond is the strip

        public final int startIndex;
        public final int segmentSize;
        public final int animationSlot;

        private LEDSegment(int startIndex, int segmentSize, int animationSlot) {
            this.startIndex = startIndex;
            this.segmentSize = segmentSize;
            this.animationSlot = animationSlot;
        }

        public void setColor(RGBWColor color) {
            clearAnimation();
            candle.setControl(new SolidColor(ledStartStringOne, LedCountPerString).withColor(color));

        }

        private void setAnimation(AnimationType animation, RGBWColor color, double speed) {
            if(animation == AnimationType.None) {
                clearAnimation();
                return;
            }
            else if(animation == AnimationType.ColorFlow) {
                setFlowAnimation(new ColorFlowAnimation(ledStartStringOne, LedCountPerString), color, speed);
                return;
            }
            else if(animation == AnimationType.Fire) {
                setFireAnimation(new FireAnimation(ledStartStringOne, LedCountPerString), color, speed);
                return;
            }
            else if(animation == AnimationType.Rainbow) {
                setRainbowAnimation(new RainbowAnimation(ledStartStringOne, LedCountPerString), speed);
                return;
            }
            else if(animation == AnimationType.SingleFade) {
                setFadeAnimation(new SingleFadeAnimation(ledStartStringOne, LedCountPerString), color, speed);
                return;
            }
            else if(animation == AnimationType.Strobe) {
                setStrobeAnimation(new StrobeAnimation(ledStartStringOne, LedCountPerString), color, speed);
                return;
            }
            else if(animation == AnimationType.Twinkle) {
                setTwinkleAnimation(new TwinkleAnimation(ledStartStringOne, LedCountPerString), color, speed);
                return;
            }
            else if(animation == AnimationType.TwinkleOff) {
                setTwinkleOffAnimation(new TwinkleOffAnimation(ledStartStringOne, LedCountPerString), color, speed);
                return;
            }
            else if(animation == AnimationType.Larson) {
                setLarsonAnimation(new LarsonAnimation(ledStartStringOne, LedCountPerString), color, speed, segmentSize, startIndex);
                return;
            }
            else if(animation == AnimationType.RgbFade) {
                setRgbFadeAnimation(new RgbFadeAnimation(ledStartStringOne, LedCountPerString), color, speed);
                return;
            }

        }

        public void fullClear() {
            clearAnimation();
            disableLEDs();
        }

        public void clearAnimation() {
                    /* clear all previous animations */
            // for (int i = 0; i < 38; ++i) {
            //     candle.setControl(new EmptyAnimation(i));
            // }
        }

        public void disableLEDs() {
            setColor(Constants.CandleConstants.black);
        }

        public void setFlowAnimation(ColorFlowAnimation animation, RGBWColor color, double speed) {
            candle.setControl(animation.withSlot(0).withColor(color));
        }

        public void setFadeAnimation(SingleFadeAnimation animation, RGBWColor color, double speed) {
            candle.setControl(animation.withSlot(0).withColor(color));
        }

        public void setFireAnimation(FireAnimation animation, RGBWColor color, double speed) {
            candle.setControl(animation.withSlot(0));
        }

        public void setStrobeAnimation(StrobeAnimation animation, RGBWColor color, double speed) {
            candle.setControl(animation.withSlot(0).withColor(color).withFrameRate(2));
        }

        public void setRainbowAnimation(RainbowAnimation animation, double speed) {
            candle.setControl(animation.withSlot(0).withFrameRate(speed));
        }

        public void setFireAnimation(FireAnimation animation, RGBWColor color, double speed, double cooling, double sparking) {
            candle.setControl(animation.withSlot(0).withFrameRate(speed).withCooling(cooling).withSparking(sparking));

        }
        public void setTwinkleAnimation(TwinkleAnimation animation, RGBWColor color, double speed) 
        {
            candle.setControl(animation.withSlot(0).withColor(color).withFrameRate(speed));
                
        }
        public void setTwinkleOffAnimation(TwinkleOffAnimation animation, RGBWColor color, double speed)
        {
            candle.setControl(animation.withSlot(0).withColor(color).withFrameRate(speed));
        }
        public void setLarsonAnimation(LarsonAnimation animation, RGBWColor color, double speed, int segmentSize, int startIndex) 
        {
            candle.setControl(animation.withSlot(0).withColor(color).withFrameRate(speed));
        }
        public void setRgbFadeAnimation(RgbFadeAnimation animation, RGBWColor color, double speed) 
        {
            candle.setControl(animation.withSlot(0).withFrameRate(speed));
        }
        public void setDefaultLEDColors() {
        }
    }

}
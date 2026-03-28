package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.SingleFadeAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.controls.ColorFlowAnimation;
import com.ctre.phoenix6.controls.LarsonAnimation;
import com.ctre.phoenix6.controls.FireAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.signals.AnimationDirectionValue;
import com.ctre.phoenix6.signals.LarsonBounceValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;
import com.ctre.phoenix6.signals.StatusLedWhenActiveValue;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants.CandleConstants;

public class CANdleSystem extends SubsystemBase {

    // ── Hardware ──────────────────────────────────────────────────────────
    // No bus string = defaults to roboRIO CAN
    private final CANdle candle = new CANdle(CandleConstants.candleId);

    // ── LED layout ────────────────────────────────────────────────────────
    // LEDs 0–7  : CANdle onboard LEDs
    // LEDs 8–37 : External strip (30 LEDs)
    private static final int STRIP_START = 8;
    private static final int STRIP_END   = 67; // inclusive

    // ── Colors ────────────────────────────────────────────────────────────
    public static final RGBWColor BLACK  = new RGBWColor(0,   0,   0,   0);
    public static final RGBWColor WHITE  = new RGBWColor(255, 255, 255, 0);
    public static final RGBWColor RED    = new RGBWColor(255, 0,   0,   0);
    public static final RGBWColor GREEN  = new RGBWColor(0,   255, 0,   0);
    public static final RGBWColor BLUE   = new RGBWColor(0,   0,   255, 0);
    public static final RGBWColor ORANGE = new RGBWColor(255, 100, 0,   0);
    public static final RGBWColor YELLOW = new RGBWColor(255, 200, 0,   0);

    // ── Constructor ───────────────────────────────────────────────────────
    public CANdleSystem() {
        CANdleConfiguration cfg = new CANdleConfiguration();
        cfg.LED.StripType        = StripTypeValue.GRB;
        cfg.LED.BrightnessScalar = 1.0;
        cfg.CANdleFeatures.StatusLedWhenActive = StatusLedWhenActiveValue.Disabled;
        candle.getConfigurator().apply(cfg);

        clearAll();
    }
@Override
    public void periodic()
    {
    }
    // ── Public API ────────────────────────────────────────────────────────

    /** Set the entire strip to a solid color. */
    public void setColor(RGBWColor color, int start, int end) {
        candle.setControl(
            new SolidColor(start, end).withColor(color)
        );
    }

    public void setRainbow(int start, int end) {
        candle.setControl(
            new RainbowAnimation(start, end)
                .withSlot(0)
        );
    }

    public void setStrobe(RGBWColor color, int start, int end) {
        candle.setControl(
            new StrobeAnimation(start, end)
                .withColor(color)
                .withSlot(0)
        );
    }

    public void setFlow(RGBWColor color, int start, int end) {
        candle.setControl(
            new ColorFlowAnimation(start, end)
                .withColor(color)
                .withDirection(AnimationDirectionValue.Forward)
                .withSlot(0)
        );
    }

    public void setFade(RGBWColor color, int start, int end) {
        candle.setControl(
            new SingleFadeAnimation(start, end)
                .withColor(color)
                .withSlot(0)
        );
    }

    public void setBand(RGBWColor color, int start, int end) {
        candle.setControl(
            new LarsonAnimation(start, end)
                .withColor(color)
                .withBounceMode(LarsonBounceValue.Front)
                .withSlot(0)
        );
    }

    public void setFire(int start, int end) {
        candle.setControl(
            new FireAnimation(start, end)
                .withCooling(0.3)
                .withSparking(0.7)
                .withSlot(0)
        );
    }

    public void clearAll() {
        setColor(BLACK,0, 45);
    }
}
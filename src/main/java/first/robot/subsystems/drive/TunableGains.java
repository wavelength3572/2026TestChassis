package first.robot.subsystems.drive;

import com.ctre.phoenix6.configs.Slot0Configs;
import java.util.Optional;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/** Publishes one motor's six closed-loop gains as Tunables and reports when any of them changes. */
class TunableGains {
  private static final String[] NAMES = {"kP", "kI", "kD", "kS", "kV", "kA"};

  private final Slot0Configs base;
  private final double[] max;
  private final double[] values;
  private final TunableDouble[] tunables = new TunableDouble[NAMES.length];

  /**
   * @param prefix Text before each gain's name on the dashboard
   * @param base Starting gains; settings other than the six numbers are kept
   * @param max Highest accepted value for each of kP, kI, kD, kS, kV, kA
   */
  TunableGains(String prefix, Slot0Configs base, double[] max) {
    this.base = base;
    this.max = max;
    values = new double[] {base.kP, base.kI, base.kD, base.kS, base.kV, base.kA};
    for (int i = 0; i < NAMES.length; i++) {
      tunables[i] = Tunables.addDouble(prefix + NAMES[i], values[i]);
    }
  }

  /** Returns the full set of gains if any changed since the last call. */
  Optional<Slot0Configs> getIfChanged() {
    boolean changed = false;
    for (int i = 0; i < NAMES.length; i++) {
      double value = Math.clamp(tunables[i].get(), 0.0, max[i]);
      if (value != values[i]) {
        values[i] = value;
        changed = true;
      }
    }
    if (!changed) return Optional.empty();

    Slot0Configs gains = base.clone();
    gains.kP = values[0];
    gains.kI = values[1];
    gains.kD = values[2];
    gains.kS = values[3];
    gains.kV = values[4];
    gains.kA = values[5];
    return Optional.of(gains);
  }
}

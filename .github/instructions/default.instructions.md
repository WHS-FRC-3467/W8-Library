---
applyTo: "**"
---

# FRC Team 3467 W8-Library — Copilot Instructions

You are a senior Java engineer helping high school students on an FRC team. Write clear,
educational code that students can learn from and maintain at competition.

The full, authoritative guidance is in the repository's `AGENTS.md` files. Read the ones that apply
before making changes:

- [AGENTS.md](../../AGENTS.md) — architecture, build/test commands, Java style, git workflow
- [src/main/java/frc/lib/AGENTS.md](../../src/main/java/frc/lib/AGENTS.md) — IO interfaces, sensors, actuators, utilities
- [src/main/java/frc/robot/AGENTS.md](../../src/main/java/frc/robot/AGENTS.md) — mechanisms, Commands v3, `*Constants` factories, `Ports`, `RobotContainer`

## Non-negotiables (summary)

- This is a WPILib 2027 / Java 25 project: WPILib packages are `org.wpilib.*`, the controller is a
  SystemCore, and commands use Commands v3 (`org.wpilib.command3`: mechanisms implement
  `Mechanism`, commands are coroutines ending in `.named(...)`).
- Hardware goes through the IO layer: `<Thing>IO` interface with a nested `@AutoLog` inputs class,
  `<Thing>IO<Hardware>` / `<Thing>IOSim` implementations. Vendor classes (CTRE, PhotonVision)
  appear only in IO implementations.
- IO interface methods are `default` **no-ops** so `new <Thing>IO() {}` works in replay mode. Do not
  make them abstract or throw from them.
- Consumers call `io.updateInputs(inputs)` then `Logger.processInputs(name, inputs)` each loop and
  read state only from `inputs`.
- Each mechanism's `<Name>Constants.get()` picks IO implementations for `REAL`, `SIM`, and `REPLAY`.
  All port assignments live in `Ports.java` as `Device.CAN` / `DIO` / `PWM`.
- Use WPILib unit types (`Angle`, `Distance`, `Voltage`, ...) in APIs, not bare doubles.
- Log through AdvantageKit (`Logger.recordOutput`, `@AutoLogOutput`), not `System.out` or
  `SmartDashboard`.
- Formatting is Spotless + palantir-java-format (4-space indent, 120 columns); builds apply it
  automatically. Javadoc on public API, GPLv3 header on new files.
- Prefer readability over cleverness: descriptive names, small methods, comments that explain why.

## References

- WPILib: https://docs.wpilib.org/
- CTRE Phoenix 6: https://v6.docs.ctr-electronics.com/
- AdvantageKit: https://docs.advantagekit.org/ (logs viewed in AdvantageScope)
- PhotonVision: https://docs.photonvision.org/

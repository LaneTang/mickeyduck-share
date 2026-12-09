# Feetech HD-1910-C001: datasheet in English

English version of [FEETECH_HD1910M_HD-1910-C001_Datasheet_2026-09-07.pdf](FEETECH_HD1910M_HD-1910-C001_Datasheet_2026-09-07.pdf) (edition A/0, 2026-09-07). Values copied from the PDF; Chinese-only parts translated. Drawings and the performance curve are only in the PDF (pages 6–7).

**Product:** HD1910M, 6 V, 12 kg·cm, TTL, plastic case, coreless motor, metal gears, 360°, magnetic encoder, dual shaft, TTL serial bus servo with force control, AMP connector.

## Environment
| Item | Value |
|---|---|
| Storage temperature | −30 to 80 °C |
| Operating temperature | −20 to 60 °C |
| Test conditions | 25 ± 5 °C, 65 ± 10 % humidity |
| Certificates | RoHS yes; ASTM F963, EN71, FCC, REACH no |

## Electrical
| Item | 4.8 V | 6 V | 7.4 V |
|---|---|---|---|
| No-load speed (±10 %) | 0.137 s/60° (73 RPM) | 0.109 s/60° (92 RPM) | 0.088 s/60° (113 RPM) |
| No-load current | ≤160 mA | ≤180 mA | ≤210 mA |
| Stall torque (±10 %) | 9 kg·cm | 12 kg·cm | 15 kg·cm |
| Stall current (±10 %) | 1.2 A | 1.6 A | 2 A |
| Idle current (stopped) | 20 mA | 20 mA | 20 mA |
| Rated torque | 2.2 kg·cm | 3 kg·cm | 3.7 kg·cm |
| Rated current | 500 mA | 690 mA | 900 mA |

Working voltage range 4–8.4 V. Torque constant Kt 7.5 kg·cm/A.

## Mechanical
| Item | Value |
|---|---|
| Size | 34 × 20 × 23 mm |
| Mechanical limit angle | none |
| Case | PA66 + 43 % glass fibre |
| Gears | metal, ratio 1/320, backlash ≤0.5° |
| Bearings | ball bearings |
| Angle sensor | 12-bit magnetic encoder |
| Weight | 21 ± 2 g |
| Output spline | 25T, OD 4.95 mm; horn screw M2.5 × 6 |
| Motor | coreless |

**Connector:** AMP2.0-3P, PVC cable 15 ± 0.5 cm, **all wires black**.
| Pin | Function |
|---|---|
| 1 | Signal (TTL serial) |
| 2 | Vcc (supply +) |
| 3 | GND (supply − and signal ground) |

## Control
| Item | Value |
|---|---|
| Command | digital packets, half-duplex async serial, 8 bit, 1 stop, no parity |
| ID range | 0–253 (factory default **ID 1**) |
| Baud rate | 38 400 bps – 1 Mbps (factory default **1 Mbps**) |
| Control | PID, adjustable |
| Neutral position | 2048 |
| Range | 360° over 0–4095; 0.088°/step (360°/4096) |
| Direction | clockwise 0 → 4095, adjustable |
| Feedback | voltage, load, current, speed, temperature, position |
| Max position update rate | 1 kHz |
| Signal high / low | 2–5 V / 0–0.45 V |

### Protection (translated)
- **Over-current:** if running current stays above 0.5 A for 2 s, output turns off. Sending a new position command clears it. Threshold and time adjustable. **Off by factory default.**
- **Over/under-voltage:** above 10 V or below 4 V the servo protects itself; it recovers when voltage is back in range. Range adjustable. **Off by factory default.**
- **Over-temperature:** torque off above 80 °C. **On by factory default.**

### Operating modes (translated)
| Mode | Meaning |
|---|---|
| 0 | Angle servo: 0–360° absolute position, can limit force using a target current |
| 1 | Constant speed: speed held as load rises |
| 2 | Constant current: current held as load rises |
| 3 | Open-loop PWM: duty cycle sets speed, no speed loop |
| 4 | **Pure position PD (for sim2real): P-D position loop. Factory default.** |

**Multi-turn mode:** up to ±7 turns of absolute position at full resolution; the turn count is lost at power-off. Lower resolution doubles the turn range.

## Reliability
| Item | Value |
|---|---|
| Life | >100 000 cycles: +60° in 0.25 s, stop 0.5 s, −60° in 0.25 s, stop 0.5 s; load 1/5 stall torque, 1/3 speed, 6 V |
| Motor noise | ≤45 dB (quiet box, 10 cm, no load) |
| Servo noise | ≤65 dB (quiet box, 10 cm, no load, 6 V) |
| Waterproof | no |

Accessories: none.

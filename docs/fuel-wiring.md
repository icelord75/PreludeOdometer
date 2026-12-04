# Fuel consumption: wiring changes

The fuel consumption modes (`I`, `F`) need **one extra signal**: the control wire of
injector #1. Nothing else in the existing wiring changes.

> **Not verified in the car yet.** Pin numbers below come from the common Honda
> OBD1 ECU pinout and must be checked on your car before connecting.

## 1. Where to take the signal

| Place | Pin / wire | Notes |
|-------|------------|-------|
| ECU connector **A**, pin **A1** | `INJ1`, brown (BRN) | Recommended: inside the cabin, no firewall pass |
| Injector #1 connector (engine bay) | the wire going to the ECU, **not** the common +12 V supply wire | Alternative |

Check with a multimeter before connecting, ignition ON, engine OFF:

- the `INJ1` wire shows about **+12 V** to ground (fed through the closed injector);
- with the engine idling it reads a bit lower on average (short pulses to ground);
  an oscilloscope shows ~2–4 ms low pulses with a 40–70 V spike at the end of each.

The other injectors (`INJ2` A3 red, `INJ3` A5 blue, `INJ4` A2 yellow) are not needed:
injection is sequential, so the firmware multiplies injector #1 by four.

## 2. Input circuit

```
 ECU A1 (INJ1) ──┬── injector #1 (unchanged)
                 │
                R1 10k   ← solder at the tap point (see safety note)
                 │
   long wire to the cluster
                 │
                 ├───────────────┬─────────┬──────── Nano A1
                 │               │         │
                R2 6.8k     D1 5.1V Z   C1 1nF (optional)
                 │               │         │
GND (odometer) ──┴───────────────┴─────────┘
```

| Part | Value | Purpose |
|------|-------|---------|
| R1 | 10 kΩ, 0.25 W | current limit, placed **at the ECU tap** |
| R2 | 6.8 kΩ | divider: 14.4 V → ~5.8 V (clamped), 12 V → 4.9 V, 9 V (cranking) → 3.6 V |
| D1 | 5.1 V zener (BZX55C5V1 or similar) | clamps the 40–70 V flyback spike (~6 mA through R1) |
| C1 | 1 nF, optional | HF noise; do not use more, it would stretch the pulses |

Levels at the Nano pin: injector closed ≈ 4.9–5.1 V (HIGH), injector open ≈ 0.2–0.6 V (LOW).
The input is **active LOW**, which is the firmware default (`INJ_ACTIVE_LOW 1`).

**Safety note:** keep R1 right at the tap point. If the long wire is ever chafed and
shorted to ground, R1 limits the current to ~1.4 mA and the injector stays closed.
Without R1 such a short holds injector #1 open and floods the cylinder.

An optocoupler is not needed: the odometer and the ECU share the vehicle ground.
If you still build an optocoupler stage that inverts the signal (pin HIGH while the
injector is open), set `INJ_ACTIVE_LOW` to `0` in `src/odometer.cpp`.

## 3. Route to the controller

The current boards have no free input for this signal, so one wire is added:

1. **Cluster harness → connection board.** The 4-pin `GAUGES` connector
   (+12 V, DIM, VSS, GND) has no spare pin. Either replace it with a 5-pin one or
   bring the wire in on a separate 1-pin connector.
2. **Connection board.** Put R2, D1 (and C1) here, next to the existing VSS and
   dimming dividers, using the board ground.
3. **Connection board → main board.** The 8-pin `MAIN BOARD` connector has an unused
   pin (pin 7, marked `–` in `schematics/Odometer wiring.docx`). The mating 7-pin
   `CONNECTION BOARD` connector on the main board has no spare pin, so either
   change it to 8 pins or solder the signal wire directly to Nano **A1**.

The Eagle schematics in `schematics/` are not updated yet.

## 4. Check after installation

1. Build with `#define DEBUG`, connect USB, `pio device monitor` (115200).
2. Engine idling: `FUEL ml` grows and the `I` mode shows about **0.6–1.2 L/h**.
3. If `I` stays at `0.0` with the engine running, the polarity or the divider is wrong:
   measure A1 (should be ~5 V with short drops to ~0 V).
4. If it is much higher than expected, check `InjDead` and that you tapped the ECU
   side wire, not the +12 V supply.

## 5. Calibration

1. Fill the tank to the top, reset `F` (long press while `F` is shown).
2. Drive at least 300–500 km, fill up to the top again.
3. New `InjFlow` = old `InjFlow` × (litres at the pump / (`F` × km / 100)).

Stock H22A injector flow is quoted as 310 or 345 cc/min depending on the source;
the default is 345.

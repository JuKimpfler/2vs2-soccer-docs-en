# SRF08

The SRF08 is an I2C ultrasonic rangefinder. The driver in the repo is mature (non-blocking, with a filter pipeline) — **but `readUS()` is commented out in `systemlib`, so all `giveUS_*()` return 0.** The library is kept for later use.

- **Board:** Teensy 4.0 (historical) · **Bus:** I2C · **Driver:** `lib/SRF08/SRF08.h` in the [teensy_code repo](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code/-/blob/master/lib/SRF08/SRF08.h)

## Use in the main program

- **Currently none:** `readUS()` is commented out in `systemlib`; all `giveUS_*()` return 0.
- **Re-integration:** the call site would be the sensor read chain (non-blocking: trigger, fetch later); the driver itself is cycle-safe.

## Non-blocking state machine

Ultrasonic needs ~65 ms per measurement — waiting in the cycle would be fatal. The driver therefore uses a state machine (`UNINITIALIZED` / `IDLE` / `RANGING` + `elapsedMillis`):

1. **Trigger** the measurement (write access)
2. Later in the cycle, check whether the result is ready (`BUSY = 0xFF` means: still running)
3. **Fetch** and filter the result — no waiting in the cycle

## Filter pipeline

The raw echo is smoothed in several stages:

| Stage | Setting |
|---|---|
| Range validation | 3–600 cm (everything else is discarded) |
| Jump guard | 40 cm — no jump between two cycles larger than that |
| Median filter | window 5 |
| EMA smoothing | α = 0.30 (`SRF08_EMA_ALPHA_DEF`) |

## Addressing and configuration

- `SRF08_ADDR` macro: the print on the module is the 8-bit value (e.g. 0xE0) → 7-bit in code (0x70)
- **Range presets** 1M…6M: registers 24…139, range = 43 mm × register + 43 mm
- **Gain presets** 0…31 (receiver amplification)
- `changeI2CAddress()` — **only run when exactly one SRF08 is on the bus** (all with the same address would be reprogrammed)

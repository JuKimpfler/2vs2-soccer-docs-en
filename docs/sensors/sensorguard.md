# SensorGuard

The SensorGuard is the **time-budget and failure system** for all sensors. Idea: a blocking or defective sensor must never stall the whole cycle or take other sensors down with it. Each sensor gets a microsecond budget; if it exceeds it repeatedly, **only it** is switched off.

- Board: both (Teensy *and* ESP32, same library)
- Driver: [lib/SensorGuard](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code/-/tree/HEAD/lib/SensorGuard) in the esp32_code repo (identical in the teensy_code)

## Use in the main program

- **Place in the cycle:** every sensor read block is wrapped in `begin()/end()/endCycle()`; at the end of each cycle the hub evaluates the total consumption against `CYCLE_WARN_US` (10 ms).
- **Effect:** after 3 failed cycles the sensor disappears from the mask; the tactics sees this via `sensorMask` (PDS channel 27) resp. `sensorMaskEsp` (channel 28).
- **Match operation:** with `setSensorProbes(false)` a failure during a match becomes final — no more retry attempts on the bus.

## Mechanism

A sensor driver wraps its read block:

```cpp
gIR.begin();            // budget clock starts
... read ...
gIR.end(allow);         // did it take too long? Everything fine?
gIR.endCycle();         // end of cycle: evaluation
```

| Element | Meaning |
|---|---|
| `begin()` / `end(allow)` | stops the budget clock; `allow` = "was allowed to read" |
| `endCycle()` | evaluates the cycle: consumption, failures, retry timer |
| `CYCLE_WARN_US` | **10 000 µs** — warning threshold for the **whole** cycle (hub) |

### Shutdown and restart

- **3 failed cycles in a row** → the culprit is removed from the sensor mask (only it, not the whole bus).
- Restart happens after `SG_RETRY_MS` = **2000 ms**, doubling on each further failure up to `SG_RETRY_MAX_MS` = **30 000 ms** (exponential).
- During a match the search for dead sensors can be **locked entirely**: `setSensorProbes(false)` resp. `setProbesAllowed(false)` — a broken sensor then causes no retry traffic on the bus at all.
- The last valid data remains standing (cache) until the sensor comes back up.

## Time budgets

Budgets per sensor in microseconds:

| Board | Sensor | Budget | Guard | Status bit |
|---|---|---|---|---|
| Teensy | IR ring | 2500 | `gIR` | `SB_T_IR` = 0 |
| Teensy | line ADC/LineDetector | 2500 | `gLine` | `SB_T_LINE` = 1 |
| Teensy | I/O expander | 2500 | `gExp` | `SB_T_EXP` = 2 |
| Teensy | INA219 | 4000 | `gIna` | `SB_T_INA` = 3 |
| ESP32 | radar (per sensor) | 3000 | per XM125 | `SB_ESP_RADAR0…3` = 0…3 |
| ESP32 | BNO055 | 3000 | `gBNO` | `SB_ESP_BNO` = 4 |
| ESP32 | SwitchBoard | 3000 | `gSW` | `SB_ESP_SWITCH` = 5 |
| ESP32 | ESP-NOW link | 4000 | `gLink` | `SB_ESP_LINK` = 6 |

## Masks in the DataSync

Current failures are reported to the respective other controller:

| Mask | Channel | Source |
|---|---|---|
| `sensorMask` | PDS channel **27** | Teensy → ESP32 (bits 0–3 = Teensy sensors) |
| `sensorMaskEsp` | PDS channel **28** | ESP32 → Teensy (bits 0–6 = ESP sensors + link) |

The Teensy uses this to e.g. blank a lost radar axis in the [position fusion](fusion.md) — the ESP32 sees the Teensy mask and knows which radar sensors are still alive.

## Pitfalls

- **Budgets are not a timeout mechanism** — a blocking I2C call is not interrupted, but evaluated *afterwards*. The buses are therefore additionally protected by library timeouts.
- **Cache behaviour:** after shutdown the driver keeps delivering the **last valid** values — the tactics see no jump to 0. Therefore always also mind the masks.
- Decoder port 7 of the 74HC138 enables **nothing** — it is used to NOT address the mouse (see [PMW3389](pmw3389.md)).

## Further reading

- Effect within the cycle: [Architecture — SensorGuard](../architecture.md#sensorguard-time-budgets-instead-of-blockades)
- Individual sensors with their guards: [BNO055](bno055.md), [Radar](radar.md), [IR ring](ir-ring.md), [ADC + lines](adc.md), [LineDetector](line-detector.md)

# PDS — Integration into this repository

> This page mirrors `lib/PDS/PDS.md` from the teensy_code repo (branch `master`).

The actual guide for the library lives in `lib/PDS/README.md` — that file is copied from the `Robotic_PDS` repository and describes the library in general. Only what is different in **this** project is documented here.

---

## Origin and updating

`lib/PDS/` is a copy of `Robotic_PDS/teensy_firmware`. It is not updated by hand but with:

```bash
python tools/sync_pds.py
```

```bash
python tools/sync_pds.py --check
```

`--check` writes nothing and only reports whether there are differences (exit code 1 = yes). If the PDS repository lives somewhere else, `--upstream PATH` helps.

---

## The two deviations from the original

| Original | Here | Why |
|---|---|---|
| `src/params.h` | `params_PDS.h` | `lib/include/params.h` is the robot's `params.h`. Two files with the same name in the same include path would shadow each other. |
| I2C defines in `params.h` | dropped | `I2C_BNO`, `BNO_ADDRESS` etc. come from `lib/include/params.h` here. |

The sync script does both automatically. `PDS.cpp` stays unchanged — references to "params.h" in its comments therefore mean `params_PDS.h`.

`channel_config.h` is **never** overwritten by the script: it contains this robot's channel assignment. If a new PDS version brings new sections there, the script reports it and you add them by hand.

`example.cpp` is the example sketch from the PDS repo. `library.json` keeps it out of the build via `srcFilter` — it has its own `setup()`/`loop()`.

---

## What the robot already uses from it

* `systemlib::initialize()` calls `PDS.init()` **and** `setupPDS()`. `setupPDS()` binds the fixed system values; their channel allocation is summarized below.
* `systemlib::readSensors()` calls `PDS.update()` — **unconditionally**, in every cycle. This is required: only `update()` reads out the RX line. If the call were gated on `PDS.linkOk()`, the link would never come back after the first dropout.
* Custom sketch values are added with `PDS.plot()` / `PDS.track()` (channels from 168, see `pds_channels.h`).

## Channel allocation

The Teensy's fixed system channels occupy the range before the radar channels.
The four radar sensors receive their measurements from the ESP32 via SerialSync
(IDs 34–49), then expose four values per sensor in `setupPDS()`. Sensor order
matches `RadarPos`: front (`Vo`), right (`Re`), back (`Hi`), left (`Li`).

| Channels | Values |
|---|---|
| 0–138 | Fixed system values, including motors, SwitchBoard and system status |
| 139 | Reserved |
| 140–143 | `Radar_Dist_Vo` … `Radar_Dist_Li`: alpha-beta-filtered peak-0 distance, counts (not mm) |
| 144–147 | `Radar_Staerke_Vo` … `Radar_Staerke_Li`: peak-0 signal strength, mdB |
| 148–151 | `Radar_Peaks_Vo` … `Radar_Peaks_Li`: number of peaks; 0 means none |
| 152–155 | `Radar_OK_Vo` … `Radar_OK_Li`: sensor connected/configured, 0/1 |
| 156–159 | `Motor_AO_Drehz_VL` … `_HR`: ESCON AO2 speed-feedback voltage, mV (1650 mV = stopped) |
| 160–163 | `Motor_AO_Strom_VL` … `_HR`: ESCON AO1 current-feedback voltage, mV |
| 164–167 | `Motor_Richtung_VL` … `_HR`: measured direction, −1/0/+1 (0 = stopped) |
| 168–193 | Available to sketch calls to `PDS.plot()` / `PDS.track()` |
| 194–199 | `PDS.enableSelfDiagnostics()`, if enabled |

Motor feedback channels 20–23 report `Speed_real` as a percentage, scaled by
`PDS_MOTOR_IST_FULLSCALE`; target channels 24–27 retain their direction sign.
The motor order is VL, VR, HL, HR. If the AO2 voltage stays at 0, 1650 or
3300 mV while driving, check the ESCON speed-output configuration and wiring;
if the voltage changes but the reported speed remains 0, check
`MOTOR_RPM_FULLSCALE`.

The `Radar (ESP)` table is shown in the Main view. Radar distances are counts,
not millimetres; see [Radar](../sensors/radar.md#data-model-radardata).
Radar values are cleared when a sensor is marked dead, rather than leaving a
stale measurement on display. The PDS diagnostic box also reports ESP-link and
radar status, and warns when motor feedback is implausible. Radar status is
reported on changes and repeated every five seconds while the ESP link is up.

---

## What is deliberately *not* switched on

| Feature | Why not |
|---|---|
| `PDS.enableWatchdog(ms)` | The Teensy would restart if `update()` is missing too long. `calibRadar()` blocks up to ~2 s per sensor — that would trigger a reset. If you want the watchdog, you must call `PDS.feedWatchdog()` at the blocking spots. |
| `if (!PDS.linkOk()) motorsStop();` | Useful when testing on the cable, but in a match the robot runs without a GUI. An emergency stop on `linkOk()` would shut it down immediately. |
| `PDS.enableSelfDiagnostics()` | Occupies channels 194–199. If needed, simply call it in `setup()`. |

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

* `systemlib::initialize()` calls `PDS.init()` **and** `setupPDS()`. `setupPDS()` binds the system values to the fixed channels 0–25 (battery, radar, field position, motors, cycle time) — see `docs/PDS_Belegung.md` in the teensy_code repo.
* `systemlib::readSensors()` calls `PDS.update()` — **unconditionally**, in every cycle. This is required: only `update()` reads out the RX line. If the call were gated on `PDS.linkOk()`, the link would never come back after the first dropout.
* Nothing left to do in the sketch; custom values are added with `PDS.plot()` / `PDS.track()` (channels from 140, see `pds_channels.h`).

---

## What is deliberately *not* switched on

| Feature | Why not |
|---|---|
| `PDS.enableWatchdog(ms)` | The Teensy would restart if `update()` is missing too long. `calibRadar()` blocks up to ~2 s per sensor — that would trigger a reset. If you want the watchdog, you must call `PDS.feedWatchdog()` at the blocking spots. |
| `if (!PDS.linkOk()) motorsStop();` | Useful when testing on the cable, but in a match the robot runs without a GUI. An emergency stop on `linkOk()` would shut it down immediately. |
| `PDS.enableSelfDiagnostics()` | Occupies channels 194–199. If needed, simply call it in `setup()`. |

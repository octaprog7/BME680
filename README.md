# BME680 MicroPython Module

## Why this library?

Most MicroPython drivers for the BME680 only return raw gas resistance in Ohms, while Bosch's official BSEC library is a closed-source C binary that is hard to integrate into MicroPython. This repository bridges that gap:

- **Ready-to-use Air Quality Index (0–100 %):** Built-in `air_quality` tracker with temperature and humidity compensation - no need to interpret raw Ohms yourself.
- **Zero-downtime reboots:** Saves calibration state (`aqi_state.json`) atomically with CRC-8 verification, skipping the long burn-in phase after a power cycle.
- **MCU-friendly & GC-safe:** Pure Python with no `numpy` dependency, $O(1)$ ring buffers, and object reuse to prevent heap fragmentation on ESP32 and RP2040.
- **Protected baseline:** Four independent validation gates prevent sudden pollution spikes or sensor hangs from corrupting your clean-air reference.


**English** | [Русский](README.ru.md)

MicroPython module for the Bosch Sensortec BME680 sensor: pressure, temperature, humidity, and gas (one metal-oxide, MOX, layer). It runs on ESP32, RP2040 (Raspberry Pi Pico), Arduino Nano RP2040 Connect, and any other board with MicroPython firmware.

> WARNING: BME680 supply voltage is 3.3 V ONLY. Do not connect it to 5 V.

The repository also includes `air_quality`, a relative Air Quality Index (AQI) tracker rewritten from the raspi-bme680-iaq algorithm (https://github.com/thstielow/raspi-bme680-iaq) for efficient operation on microcontrollers (MCU).

Terms used below are collected in the project glossary (in Russian): [glossary.md](glossary.md). Each key English term is given with its Russian counterpart, for example baseline (RU: эталон чистоты) or burn-in (RU: прогрев).

## Contents
- [Wiring](#wiring)
- [Installation](#installation)
- [Pictures](#pictures)
- [Relative Air Quality Index (AQI)](#relative-air-quality-index-aqi)
- [How the tracker works](#how-the-tracker-works)
- [Burn-in](#burn-in)
- [Baseline snapshots and gates](#baseline-snapshots-and-gates)
- [State file](#state-file)
- [Save statuses](#save-statuses)
- [Diagnostics and exit reasons](#diagnostics-and-exit-reasons)
- [Heater and temperature measurement](#heater-and-temperature-measurement)
- [Limitations](#limitations)
- [Documentation](#documentation)
- [License](#license)

## Wiring
1. VCC -> 3.3 V
2. GND -> GND
3. SDA -> SDA (for example GPIO 8 on RP2040)
4. SCL -> SCL (for example GPIO 9 on RP2040)

## Installation
1. Flash MicroPython firmware to your board.
2. Upload the following files and folders to the board:
   - `main.py`
   - `bme680mod.py`
   - `sensor_pack_2` (folder)
   - `air_quality` (folder)
3. Open `main.py` in Thonny, VS Code, or another IDE and run it.

## Pictures
- IDE screenshot: [bme680ide.png](bme680ide.png)
- Breadboard wiring: [bme680board.jpg](bme680board.jpg)

---

## Relative Air Quality Index (AQI)

The `air_quality` package computes a relative index from 0 % to 100 %:

- 100 % - the current air is as clean as (or cleaner than) the baseline (RU: эталон) the sensor recorded during calibration;
- 0 % - heavy pollution: the gas sensor resistance dropped relative to the baseline.

Formula:

    air_quality = 100 * min((comp_gas / gas_baseline)^2, 1.0)

Important: this is NOT the Bosch BSEC IAQ and NOT the EPA AQI (both are 0..500 where higher is worse). This scale is inverted and relative: it tracks dynamics ("cleaner / dirtier"), not absolute concentrations in ppm.

Scale:

| Range     | Assessment                                               |
|-----------|----------------------------------------------------------|
| 90..100 % | clean air (normal humidity/temperature variation)        |
| 70..89 %  | light pollution (cooking, mild household odor)           |
| 40..69 %  | noticeable pollution (perfume, hairspray, tobacco smoke) |
| 0..39 %   | critical pollution (solvents, gasoline, smoke)           |

### Why its own code and not BSEC
- Closed source: Bosch ships BSEC as compiled binaries (.a/.o) for specific architectures.
- Complex MicroPython integration: needs a C wrapper (FFI) and a firmware build.
- Architectural limits: binaries target specific cores (ARM Cortex-M4, ESP32 via ESP-IDF).
- Licensing: commercial use requires registration and an agreement with Bosch.
- Resources: notable RAM and Flash usage, critical for low-cost MCUs.

What BSEC gives for comparison: IAQ 0..500, eCO2 in ppm, bVOC in ppm, and automatic drift compensation. BME680 has no real CO2 sensor, so BSEC eCO2 and bVOC are indirect (derived from VOCs).

### Key features
- Pure Python: no heavy dependencies such as numpy.
- Resource efficient: a ring buffer (RU: кольцевой буфер) gives O(1) operations and minimal RAM usage.
- State persistence: calibration data is saved to a JSON file (`aqi_state.json`); after a reboot the sensor does not need to redo burn-in and continues from saved data.
- Robustness: strict input validation, NaN/Inf protection, and low garbage collector (GC) pressure during measurements.

### update() result (AQIResult)
`AirQualityIndex.update(...)` returns an `AQIResult` object with fields `air_quality`, `accuracy`, `comp_gas`, `gas_baseline`, and `absolute_humidity`.

Important: the object is reused - the tracker updates the same instance on every call, so do not keep a reference between calls. Take a snapshot of the fields instead:

```python
res = tracker.update(t, h, gas)
if res is not None:
    snapshot = (res.air_quality, res.accuracy, res.comp_gas,
                res.gas_baseline, res.absolute_humidity)
```

### accuracy (RU: уверенность)
A BSEC-like accuracy level from 0 to 3:

| Value | Meaning                                                         |
|-------|-----------------------------------------------------------------|
| 0     | Stabilizing: burn-in (RU: прогрев) not finished                 |
| 1     | Low: fewer than `gas_recal_period` working cycles after burn-in |
| 2     | Medium: from `gas_recal_period` to `10 * gas_recal_period`      |
| 3     | High: `10 * gas_recal_period` and more                          |

`accuracy = 3` is part of the definition of a clean measurement (RU: чистый замер).

## How the tracker works

Data path of a single measurement:

```
BME680
  |  raw T, RH, gas (Ohms)
  v
Compensation (humidity + temperature)
  |  comp_gas - "reduced" resistance
  v
Calibration window (ring buffer)  -->  Baseline
  |                                      |
  +------------- comparison ------------+
                    |
                    v
             AQI, 0..100 %
```

### Compensation (RU: компенсация)
The gas layer resistance depends on humidity and temperature, so raw Ohms are reduced to `comp_gas`:

    comp_gas = gas * exp(-ph_slope * abs_hum) * exp(t_slope * (T - t_ref))

- `ph_slope` - humidity compensation slope `d(ln R)/d(abs_hum)`, measured on a specific board;
- `t_slope` - temperature coefficient `d(ln R)/dT`; zero disables the correction;
- `t_ref` - reference temperature of the temperature correction;
- `abs_hum` - absolute humidity (g/m3) computed from T and RH via the Magnus formula.

Only `comp_gas` enters the calibration window and the state file, so measurements taken at different room conditions can be compared.

### Calibration window and baseline
- The calibration window (RU: калибровочное окно) is a ring buffer of `_MAX_CALIBRATION_SIZE` (100) `comp_gas` cells.
- A new value is added not every cycle but once per `gas_recal_period` measurements, so the window covers about `100 * gas_recal_period` measurements (~100 minutes at typical settings).
- The baseline (RU: эталон чистоты) is the arithmetic mean of the window and slowly follows the real air and the sensor drift.
- Habituation effect (RU: эффект привыкания): long-lasting pollution becomes the new norm over the window span. To reset the baseline, delete the state file and recalibrate in clean air.

## Burn-in

"Burn-in" (RU: прогрев) in this project means two different things - do not confuse them:

1. Short-term (hardware) warm-up: 20..40 ms before each measurement. Checked by the driver flags `heat_stab` and `gas_valid`. If either is false, the gas reading is not ready and is skipped.
2. Long-term (software) burn-in: the first `burn_in_cycles` accepted measurements after power-up. During this time the heater and the sensing layer reach a steady state, and `update()` returns `None` ("warming up").

The software burn-in has two phases:
- head (RU: голова): while `burn_in_remaining >= _BURN_IN_TAIL` (60), the tracker collects nothing, it just waits for the layer to reach a plateau;
- tail (RU: хвост): the last `_BURN_IN_TAIL` (60) accepted measurements. The calibration window is cleared at the start of the tail, then filled with fresh `comp_gas`, and on the last burn-in cycle the baseline becomes the mean of that window.

This way only the stabilized section enters the baseline, without the initial "garbage" and without a single random outlier.

Note: `main.py` runs an additional warm-up block before the tracker burn-in starts, so the tracker collects the baseline from an already stabilized signal.

## Baseline snapshots and gates

A snapshot (RU: снимок) is the act of writing the current baseline to the state file at one moment, like a photo. Writing the baseline is the most responsible action of the program, so four independent gates (RU: гейты) must all be open at once before a clean snapshot is taken:

| # | Gate | What it checks | If closed |
|---|------|----------------|-----------|
| 1 | Streak length (`is_ready`) | Enough clean measurements in a row | A single outlier does not overwrite the baseline |
| 2 | Flatness (`is_flat`) | The signal is on a plateau, not on a slope | Do not snapshot "on the rise" |
| 3 | Agreement (`gap_mean`) | Signal and baseline currently almost match | Do not write the baseline at a large mismatch |
| 4 | Stability (`BaselineStability`) | The baseline behaves smoothly over recent recalibrations | Do not fix a "jumping" baseline |

- gap (RU: гэп) = `|comp_gas - baseline| / baseline`.
- A clean measurement (RU: чистый замер) requires both `accuracy = 3` and `air_quality >= threshold` (`CLEAN_AQI_THRESHOLD`, 95 %).
- A clean streak (RU: серия чистых замеров) is a continuous run of clean measurements; any non-clean measurement breaks it and resets the accumulated statistics.

Two kinds of snapshots appear in the logs:
- burn-in snapshot (RU: снимок прогрева): the baseline is fixed right after burn-in finishes;
- clean snapshot (RU: чистый снимок): the baseline is updated in confirmed clean air (all gates open).

If the gas reading is invalid, `main.py` does not call `update()`, so the clean streak is paused, not reset: a hung sensor is not pollution.

## State file

The state file (RU: файл состояния), `aqi_state.json`, has this format:

- the first line is a header `crc8=0xNN` with the CRC-8 of the JSON payload;
- the second line is the JSON state string.

CRC-8 (polynomial `0x31`, initial value `0xFF`) detects silent corruption (a flash bit flip or a manual edit): on mismatch the state is rejected and the program prints "starting fresh" and recalibrates.

Version: `version` (currently 5). A file with a different version or different calibration parameters is rejected.

Fields:
- state fields, restored as is: `burn_in_total`, `burn_in_remaining`, `gas_baseline`, `gas_cal_data` (the window), `gas_recal_step`, `cycle_count`;
- calibration-parameter fields, verified (not restored) against the constructor: `version`, `ph_slope`, `t_slope`, `t_ref`.

A checkpoint (RU: чекпойнт прогрева) is a periodic save during burn-in so that a power loss does not reset the progress to zero; such a file has `burn_in_remaining > 0` and `gas_baseline = 0`.

Saving is atomic: data is written to `*.tmp` first and then `os.rename` replaces the target file (on POSIX/LittleFS the replace is atomic).

## Save statuses

`save_to_file()` returns an int status code (not a bool), so the caller can distinguish a real write from "already up to date":

| Constant         | Value | Meaning                                                                                                                   |
|------------------|-------|---------------------------------------------------------------------------------------------------------------------------|
| `SAVE_WRITTEN`   | 1     | The state was written to disk now                                                                                         |
| `SAVE_UNCHANGED` | 0     | The state did not change since the last successful write in this session; the presence of the file on disk is NOT checked |
| `SAVE_EMPTY`     | -1    | Nothing to save: no accepted measurements yet (`cycle_count == 0`)                                                        |
| `SAVE_ERROR`     | -2    | The write failed: an exception was caught by the `save_state()` wrapper                                                   |

All codes are declared in `air_quality/tracker.py`. `SAVE_ERROR` is returned only by the `save_state()` wrapper in `main.py`; the tracker itself never emits it.

After burn-in, `main.py` writes the state only on a confirmed snapshot (all gates open); it deliberately does not save in `finally`, so that an unverified window cannot overwrite a verified baseline.

## Diagnostics and exit reasons

- The cycle (RU: цикл) is one `update()` call that passed input validation and incremented `cycle_count`.
- The period and frequency of the cycle are computed from the actual sensor timing and used to convert all time constants into cycles; the calculated period is printed at startup.
- `InvalidGasGuard` (RU: страховка от зависшего датчика) counts consecutive invalid gas readings and stops the session if there are too many: a hung sensor is not pollution.
- `MAX_MAIN_CYCLES` is the session budget in cycles, computed from `SESSION_TIME_S` and the actual frequency (protection against an endless session).
- `MAX_CLEAN_SAVES` (default 3) is how many clean snapshots are needed to finish the session normally.

Exit reasons (printed in the final log line):
- `Max clean snapshots reached.` - the required number of clean snapshots was made;
- `Cycle budget.` - `cycle` reached `MAX_MAIN_CYCLES`;
- `too many invalid gas readings` - `InvalidGasGuard` fired (hardware failure, not pollution);
- `state save failed` - snapshot write failed `MAX_SAVE_FAILS` times in a row (flash failures);
- `Interrupted by user` - Ctrl-C was pressed.

Final log line format:

    Exit: <reason> after N cycles, snapshots X/Y (M min SS s, period P ms/cycle (calc C), ~F Hz)

where `N` is the number of cycles, `X/Y` is the confirmed clean snapshots out of `MAX_CLEAN_SAVES`, `P` is the measured average period, `C` is the calculated period used for the counters, and `F` is the average frequency.

## Heater and temperature measurement

The BME680 has a built-in heater used to measure the gas sensing layer resistance. When gas measurement is enabled, the heater periodically heats the layer, so the temperature reported by the BME680 itself may be higher than the real ambient temperature (this is the chip temperature, not the room temperature).

Therefore:
- the temperature from BME680, read at the same time as or right after an active gas measurement, may be too high;
- for accurate temperature measurement, disable the heater and gas measurement;
- if you only need pressure, humidity, and temperature, do not enable the heater;
- for accurate temperature control, use a separate temperature sensor not related to BME680.

Disable the heater:

```python
while bme.get_gas_meas_status()[1] or bme.get_gas_meas_status()[2]:
    pass                       # wait for the current measurement cycle to finish
bme.heater_disable()
bme.start_measurement()        # physically writes ctrl_gas_0/1 and starts a TPH cycle
```

Enable the heater:

```python
bme.heater_enable()
bme.start_measurement()        # the res_heat/gas_wait/idac profiles are in the cache
```

Note: with the heater off, gas resistance cannot be measured, so the gas value is invalid at that moment.

## Limitations

1. The index is relative: the first run must be done in a ventilated room to set the clean-air reference. It does not measure ppm (CO2 or VOC).
2. Habituation effect: the baseline is a moving average over the window (~100 minutes); long-lasting pollution becomes the new norm. To reset, delete the state file and recalibrate in clean air.
3. Profile dependence: changing the temperature or the heating time invalidates the old calibration. Do not change the profile after setup.
4. The sensor reacts to any VOC (resistance drop) but does not determine their chemical composition.
5. The reported temperature is the BME680 chip temperature, not the room temperature.

This is a tool for tracking dynamics ("cleaner / dirtier"), not a laboratory analyzer. For a real Bosch AQI (0..500) use BSEC2 with a C wrapper.

## Documentation
- BME680 datasheet: [documentation/bst-bme680-ds001.pdf](documentation/bst-bme680-ds001.pdf)
- BME680 application note (AN014): [documentation/bst-bme680-an014.pdf](documentation/bst-bme680-an014.pdf)
- Project glossary of terms (in Russian): [glossary.md](glossary.md)

## License
MIT. See [LICENSE](LICENSE).

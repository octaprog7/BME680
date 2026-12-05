# BME680 MicroPython Module

MicroPython module for working with the Bosch Sensortec BME680 (pressure, temperature, humidity, and gas) sensor.

Just connect your BME680 board to an ESP32, RP2040 (Raspberry Pi Pico), Arduino Nano RP2040 Connect, or any other board with MicroPython firmware.

WARNING: Supply voltage for BME680 is 3.3 Volts ONLY! Do not connect to 5V.

## Wiring
1. VCC -> 3.3V
2. GND -> GND
3. SDA -> SDA (e.g., GPIO 8 on RP2040)
4. SCL -> SCL (e.g., GPIO 9 on RP2040)

## Installation
1. Flash MicroPython firmware to your board.
2. Upload the following files and folders to the board:
   - main.py
   - bme680mod.py
   - sensor_pack (folder)
   - air_quality (folder)
3. Open main.py in your IDE (Thonny, VSCode, etc.) and run it.

---

# Pictures

## IDE
[IDE Screenshot](https://github.com/octaprog7/BME680/blob/master/bme680ide.png)

## Breadboard
[Breadboard Wiring](https://github.com/octaprog7/BME680/blob/master/bme680board.jpg)

---

# Relative Air Quality Index (AQI)

## RU: Относительный индекс качества воздуха

В состав проекта входит пакет air_quality, основанный на алгоритме raspi-bme680-iaq (https://github.com/thstielow/raspi-bme680-iaq), но переработанный для эффективной работы на микроконтроллерах (MCU).

Ключевые особенности:
- Полностью на Python: Никаких тяжелых зависимостей вроде numpy.
- Экономия ресурсов: Использует кольцевой буфер (RingBuffer), что обеспечивает скорость операций O(1) и минимальное потребление RAM.
- Сохранение состояния: Калибровочные данные автоматически сохраняются в JSON-файл (aqi_state.json). При перезагрузке микроконтроллера датчику не нужно заново проходить 5-минутный прогрев (burn-in) - он сразу продолжает работу с сохраненными данными.
- Надежность: Строгая проверка входных данных, защита от NaN/Inf и низкая нагрузка на сборщик мусора (GC) во время измерений.

Как это работает:
Модуль выдает относительный индекс качества воздуха от 0% до 100%:
- 100% = текущий воздух чище или равен зафиксированному базовому уровню ("чистый воздух").
- 0% = сильное загрязнение (сопротивление газового датчика упало относительно базового уровня).

Важное примечание: Данный модуль вычисляет относительный индекс. Он не является алгоритмом Bosch BSEC. Если вашему проекту требуются абсолютные значения (например, eCO2 в ppm или точный VOC-индекс по стандарту Bosch), нужно использовать официальную библиотеку BSEC2 с компиляцией C-обертки.
Но для большинства задач слежения и автоматизации за качеством воздуха, данного относительного трекера будет достаточно!

### Результат update() (AQIResult)
`AirQualityIndex.update(...)` возвращает объект `AQIResult` с полями `air_quality`, `accuracy`, `comp_gas`, `gas_baseline`, `absolute_humidity`.
Важно: это переиспользуемый объект - трекер обновляет один и тот же экземпляр при каждом вызове, поэтому сохранять ссылку между вызовами нельзя. Для сохранения значения делайте снимок полей:
```python
res = tracker.update(t, h, gas)
if res is not None:
    snapshot = (res.air_quality, res.accuracy, res.comp_gas,
                res.gas_baseline, res.absolute_humidity)
```


## Нагреватель BME680 и влияние на измерение температуры

Датчик BME680 содержит встроенный нагреватель, который используется для измерения сопротивления чувствительного элемента.
Если включено измерение качества воздуха, нагреватель периодически нагревает чувствительный элемент.
Из-за этого температура, измеряемая самим BME680, может быть выше реальной температуры окружающей среды.

Поэтому:

- показания температуры от BME680, полученные одновременно или сразу после активного качества воздуха, могут быть завышены;
- для точного измерения температуры рекомендуется отключать нагреватель и измерение качества воздуха;
- если нужны только давление/влажность/температура, то нагреватель включать не надо!
- для точного контроля температуры желательно использовать отдельный датчик температуры, не связанный с BME680.

### выключить нагреватель
```python
while bme.get_gas_meas_status()[1] or bme.get_gas_meas_status()[2]:
    pass                       # дождаться конца текущего цикла измерения
bme.heater_disable()
bme.start_measurement()        # физическая запись ctrl_gas_0/1 и запуск TPH-цикла
```
### включить нагреватель
```python
bme.heater_enable()
bme.start_measurement()        # профили res_heat/gas_wait/idac в кэше
```

Важно: при выключенном нагревателе измерение газового сопротивления невозможно, поэтому значение газа в этот момент будет недействительным.
---

## EN: Relative Air Quality Index (AQI)

The project includes a highly optimized air_quality package, based on the raspi-bme680-iaq algorithm (https://github.com/thstielow/raspi-bme680-iaq), but completely rewritten for efficient operation on microcontrollers (MCU).

Key Features:
- Pure Python: No heavy dependencies like numpy.
- Resource Efficient: Uses a custom RingBuffer, ensuring O(1) operation speed and minimal RAM consumption.
- State Persistence: Calibration data is automatically saved to a JSON file (aqi_state.json). Upon MCU reboot, the sensor does not need to undergo the 5-minute burn-in process again; it instantly resumes operation with saved data.
- Robustness: Strict input validation, protection against NaN/Inf, and low Garbage Collector (GC) pressure during measurements.

How it works:
The module outputs a relative air quality index from 0% to 100%:
- 100% = current air is cleaner than or equal to the recorded baseline ("clean air").
- 0% = heavy pollution (gas sensor resistance has dropped significantly relative to the baseline).

Important Note: This module calculates a relative index. It is not the proprietary Bosch BSEC algorithm. If your project requires absolute values (e.g., eCO2 in ppm or official Bosch VOC index), you must use the official BSEC2 library with a C-wrapper.

### update() result (AQIResult)
`AirQualityIndex.update(...)` returns an `AQIResult` object with fields `air_quality`, `accuracy`, `comp_gas`, `gas_baseline`, `absolute_humidity`.
Important: it is a reusable object - the tracker updates the same instance on every call, so do not keep a reference between calls. Take a snapshot of the fields instead:
```python
res = tracker.update(t, h, gas)
if res is not None:
    snapshot = (res.air_quality, res.accuracy, res.comp_gas,
                res.gas_baseline, res.absolute_humidity)
```
# MIT license
# Copyright (c) 2022-2026 Roman Shevchik
"""
Утилиты для расчета качества воздуха.

Формулы для работы с влажностью и газовым датчиком BME680.
"""
import math

# Постоянные
ZERO_KELVIN: float = 273.15
# Формула Магнуса для воды (верно для температуры 0..100 гр. Ц.)
MAGNUS_A: float = 17.62
MAGNUS_B: float = 243.12      # гр. Ц.
# Удельная газовая постоянная для водяного пара, Дж./(кг*K)
R_VAPOR: float = 461.52


def get_water_sat_density(temperature: float) -> float:
    """Плотность насыщения водяного пара при заданной температуре.

    Использует формулу Магнуса (давление насыщенного пара) и уравнение
    идеального газа. Публичная функция с проверкой входа; на горячем пути
    используйте _water_sat_density().

    :param temperature: температура, гр. Ц.
    :return: плотность насыщения rho_max, кг/куб. м.
    """
    if not math.isfinite(temperature):
        raise ValueError(f"Temperature must be finite, got {temperature}")
    return _water_sat_density(temperature)


def _water_sat_density(temperature: float) -> float:
    """Плотность насыщения водяного пара без проверки входа (быстрый путь).

    Вызывать только с конечной температурой (проверку делает вызывающий).

    :param temperature: температура, гр. Ц.
    :return: плотность насыщения rho_max, кг/куб. м.
    """
    # Давление насыщения по Magnus (в Па)
    e_sat = 611.2 * math.exp((MAGNUS_A * temperature) / (MAGNUS_B + temperature))
    # Плотность по уравнению идеального газа: rho = е / (R_v * T)
    return e_sat / (R_VAPOR * (temperature + ZERO_KELVIN))


def get_absolute_humidity(relative_humidity: float, water_sat_density: float) -> float:
    """Абсолютная влажность воздуха.

    Публичная функция с проверкой входа; на горячем пути используйте
    _absolute_humidity().

    :param relative_humidity: относительная влажность, % (0..100).
    :param water_sat_density: плотность насыщения, кг/куб. м.
    :return: абсолютная влажность, г/куб. м.
    """
    if not (math.isfinite(relative_humidity) and math.isfinite(water_sat_density)):
        raise ValueError("Inputs must be finite")
    if not 0.0 <= relative_humidity <= 100.0:
        raise ValueError(f"relative_humidity must be in [0, 100], got {relative_humidity}")
    return _absolute_humidity(relative_humidity, water_sat_density)


def _absolute_humidity(relative_humidity: float, water_sat_density: float) -> float:
    """Абсолютная влажность без проверки входа (быстрый путь).

    Вызывать только с проверенными аргументами.

    :param relative_humidity: относительная влажность, % (0..100).
    :param water_sat_density: плотность насыщения, кг/куб. м.
    :return: абсолютная влажность, г/куб. м.
    """
    # x10 = x1000 (кг->г) / 100 (%->доли)
    return 10.0 * relative_humidity * water_sat_density


def compensate_gas_res(
    gas_resistance: float,
    slope: float,
    absolute_humidity: float,
) -> float:
    """Компенсация экспоненциального влияния влажности на сопротивление газа.

    Модель: R_comp = R_raw * exp(slope * AH).
    Публичная функция с проверкой входа; на горячем пути используйте
    _compensate_gas_res().

    :param gas_resistance: сырое сопротивление газа, Ом.
    :param slope: наклон компенсации (обычно 0.03).
    :param absolute_humidity: абсолютная влажность, г/куб. м.
    :return: компенсированное сопротивление, Ом.
    """
    if not math.isfinite(gas_resistance) or gas_resistance <= 0:
        raise ValueError(f"gas_resistance must be positive finite, got {gas_resistance}")
    return _compensate_gas_res(gas_resistance, slope, absolute_humidity)


def _compensate_gas_res(gas_resistance: float, slope: float, absolute_humidity: float) -> float:
    """Компенсация влияния влажности без проверки входа (быстрый путь).

    Модель: R_comp = R_raw * exp(slope * AH).
    Вызывать только с положительным конечным gas_resistance.

    :param gas_resistance: сырое сопротивление газа, Ом.
    :param slope: наклон компенсации (обычно 0.03).
    :param absolute_humidity: абсолютная влажность, г/куб. м.
    :return: компенсированное сопротивление, Ом.
    """
    return gas_resistance * math.exp(slope * absolute_humidity)


def get_mean(iterable) -> float:
    """Среднее арифметическое последовательности.

    :raises ValueError: если последовательность пуста.
    """
    if hasattr(iterable, '__len__'):
        n = len(iterable)
        if n == 0:
            raise ValueError("Cannot compute mean of empty sequence")
        return sum(iterable) / n

    total = 0.0
    n = 0
    for x in iterable:
        total += x
        n += 1
    if n == 0:
        raise ValueError("Cannot compute mean of empty sequence")
    return total / n

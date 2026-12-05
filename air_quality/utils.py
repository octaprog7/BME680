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
    используйте water_sat_density_unchecked().

    :param temperature: температура, гр. Ц. Допустимый диапазон -40..85
        (рабочий диапазон датчика BME680); он также исключает полюс формулы
        Магнуса при -243.12 гр. Ц.
    :return: плотность насыщения rho_max, кг/куб. м.
    :raises ValueError: если температура не конечна или вне -40..85.
    """
    if not (math.isfinite(temperature) and -40.0 <= temperature <= 85.0):
        raise ValueError(f"Temperature must be in [-40, 85] deg C, got {temperature}")
    return water_sat_density_unchecked(temperature)


def water_sat_density_unchecked(temperature: float) -> float:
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
    absolute_humidity_unchecked().

    :param relative_humidity: относительная влажность, % (0..100).
    :param water_sat_density: плотность насыщения, кг/куб. м (>= 0).
    :return: абсолютная влажность, г/куб. м.
    :raises ValueError: если входы не конечны, влажность вне 0..100 или
        плотность насыщения отрицательна.
    """
    if not (math.isfinite(relative_humidity) and math.isfinite(water_sat_density)):
        raise ValueError("Inputs must be finite")
    if not 0.0 <= relative_humidity <= 100.0:
        raise ValueError(f"relative_humidity must be in [0, 100], got {relative_humidity}")
    if water_sat_density < 0.0:
        raise ValueError(f"water_sat_density must be >= 0, got {water_sat_density}")
    return absolute_humidity_unchecked(relative_humidity, water_sat_density)


def absolute_humidity_unchecked(relative_humidity: float, water_sat_density: float) -> float:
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
    compensate_gas_res_unchecked().

    :param gas_resistance: сырое (не обработанное) сопротивление газа, Ом.
    :param slope: наклон компенсации (обычно 0.03).
    :param absolute_humidity: абсолютная влажность, г/куб. м (>= 0).
    :return: компенсированное сопротивление, Ом.
    :raises ValueError: если gas_resistance не положительно/не конечно,
        slope не конечно или absolute_humidity не конечно/отрицательна.
    """
    if not math.isfinite(gas_resistance) or gas_resistance <= 0:
        raise ValueError(f"gas_resistance must be positive finite, got {gas_resistance}")
    if not math.isfinite(slope):
        raise ValueError(f"slope must be finite, got {slope}")
    if not (math.isfinite(absolute_humidity) and absolute_humidity >= 0.0):
        raise ValueError(f"absolute_humidity must be finite and >= 0, got {absolute_humidity}")
    return compensate_gas_res_unchecked(gas_resistance, slope, absolute_humidity)


def compensate_gas_res_unchecked(gas_resistance: float, slope: float, absolute_humidity: float) -> float:
    """Компенсация влияния влажности без проверки входа (быстрый путь).

    Модель: R_comp = R_raw * exp(slope * AH).
    Вызывать только с положительным конечным gas_resistance.

    :param gas_resistance: сырое (не обработанное) сопротивление газа, Ом.
    :param slope: наклон компенсации (обычно 0.03).
    :param absolute_humidity: абсолютная влажность, г/куб. м.
    :return: компенсированное сопротивление, Ом.
    """
    return gas_resistance * math.exp(slope * absolute_humidity)

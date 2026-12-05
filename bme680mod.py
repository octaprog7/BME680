# MIT license
# Copyright (c) 2022-2026 Roman Shevchik
"""
Драйвер датчика BME680 (Bosch Sensortec) для MicroPython.
Газ, давление, температура, влажность, кэш конфигурации на BitFields.

Соглашения: сеттеры конфигурации (set_oversampling, set_iir_filter,
set_channels, _heater_set_*, set_field) меняют только кэш битовых полей и
байтовый массив _heater_pending. Физическая запись в регистры датчика выполняется только в методе start_measurement()!

Что такое термин 'прогрев' датчика?
-----------------------------------
Есть два разных уровня прогрева:
1. Краткосрочный (аппаратный, 20-40 мс.)

    Нагреватель датчика достигает рабочей температуры (например, 300 гр. Цельсия) перед каждым циклом измерения.
    Как определяется: самим датчиком BME680 через внутренние флаги heat_stab и gas_valid. Если heat_stab=False, то код просто игнорирует это измерение как неверное.

2. Долгосрочный (программный burn-in, 5-30 мин.)

    Что это: Первичная стабилизация чувствительного слоя датчика после включения питания для набора эталона "чистого воздуха".
    Как определяется: Нашим трекером через счетчик циклов (burn_in_remaining). Пока счетчик > 0, трекер только набирает последние отсчёты сопротивления и усредняет их.
    Как только счетчик достигает 0, базовая линия (gas_baseline) = среднее последних отсчётов считается установленной, и начинается полноценный расчет AQI.


| Параметр | Краткосрочный прогрев | Долгосрочный burn-in |
| :--- | :--- | :--- |
| **Длительность** | 20-40 мс | 5-30 минут |
| **Что прогревается** | Нагреватель датчика (до 300 гр. Ц.) | Чувствительный слой датчика |
| **Когда происходит** | Перед каждым измерением | Только при первом включении |
| **Как определяется готовность** | Флаги `heat_stab` и `gas_valid` | Счетчик `burn_in_remaining` |
| **Кто контролирует** | Драйвер BME680 | Трекер `AirQualityIndex` |
| **Что происходит при сбое** | Пропуск одного измерения | Требуется перезапуск burn-in |
| **Сохраняется между перезагрузками** | Нет | Да (в файле `aqi_state.json`) |


Вывод: аппаратную готовность к измерению проверяет драйвер (флаги), а готовность к расчету качества воздуха определяет трекер (обнуление счетчика циклов).

Как повторно сделать burn-in!?
===============================
Если Вы хотите сбросить калибровку и заново запустить burn-in (например, после смены помещения или при подозрении на устаревшую baseline), сделайте следующее:
1. Подготовьте чистый воздух:
    Перейдите в помещение с заведомо чистым воздухом:

        Откройте окна и проветрите комнату 10-15 минут.
        Или поместите датчик на улицу (балкон, двор).
        Рядом не должно быть источников запаха (кухня, краска, духи, табачный дым)

2. Удалите файл состояния:
    Их файловой системы микроконтроллера удалите файл aqi_state.json:
    Через REPL (интерактивный режим MicroPython):
    >import os
    >os.remove("aqi_state.json")

3. Перезапустите скрипт:
    Запустите main.py заново. Трекер автоматически:
        Не найдет файл состояния!
        Выведет сообщение: Starting AQI tracker from scratch.
        Начнет burn-in с нуля (счетчик burn_in_remaining = 300).

4. Дождитесь завершения burn-in:
    Во время burn-in вы будете видеть сообщения:
    -> Air quality: warming up... (burn-in remaining: 299)
    -> Air quality: warming up... (burn-in remaining: 298)
    ...
    -> Air quality: warming up... (burn-in remaining: 0)
    -> Air quality: 100.0% (acc=1, ...)  (Burn-in завершен!!!)

    Это займет примерно 5 минут при частоте измерений 1 раз в секунду.

5. Продолжайте работу:
    После завершения burn-in трекер:

        Установит новое значение gas_baseline (эталон чистого воздуха) и сохранит его в aqi_state.json.
        Начнет показывать реальные значения AQI.

    При следующих перезагрузках микроконтроллера burn-in не потребуется - трекер загрузит сохраненное состояние из файла.

Когда нужно повторять burn-in
-----------------------------
    Обязательно:

    1. При первом использовании датчика.
    2. После переезда в другое помещение (другой климат, высота над уровнем моря).
    3. Если AQI постоянно показывает низкие значения (< 50%) в течение нескольких дней.

    По желанию:

    1. Раз в 1-3 месяца для сброса накопленных ошибок.
    2. Если вы подозреваете, что baseline устарел.

Когда НЕ нужно повторять burn-in
---------------------------------
    1. При обычной перезагрузке микроконтроллера (состояние сохраняется в файле)
    2. При кратковременных изменениях температуры/влажности (трекер адаптируется автоматически)


BME680 измеряет напрямую только 4 физические величины:
-----------------------------------------------------
    1. Сопротивление, Ом: чувствительный слой меняет сопротивление при контакте с газами. Это 'сырые' данные для оценки качества воздуха.
    2. Ёмкость, %RH: преобразуется во внутреннюю относительную влажность.
    3. Давление (Па): измеряет микродеформацию кремниевой мембраны.
    4. Температуру, (гр. Цельсия): Измеряет нагрев собственного кристалла (часто на 1-2 гр. Цельсия выше реальной температуры комнаты из-за работы газового нагревателя).

Чего он НЕ измеряет напрямую:
-----------------------------
    Концентрацию CO2 или VOC в ppm (это только статистические догадки(!) алгоритмов).
    Индекс качества воздуха (AQI) или абсолютную влажность (г/м3) - это чистая математика, которую считает Python-код.
"""

import array
import struct
from micropython import const
from sensor_pack_2.bus_service import I2cAdapter
from sensor_pack_2.base_sensor import DeviceEx, Iterator, check_value
from sensor_pack_2.bmp_common import (IBaseAirPresSensor, OversamplingCoeff, MeasChannels,
                                      SensorID, SensorMode)
from sensor_pack_2.bitfield import BitFields, bit_field_info


"""
Адреса регистров датчика BME680. Источник: BST-BME680-DS001, ревизия 1.8 (август 2022),
раздел 5 "Global memory map and register description".
Адреса даны для интерфейса I2C. В режиме SPI карта памяти делится на страницы:
страница 0 (0x80..0xFF, активна по умолчанию) и страница 1 (0x00..0x7F, регистры
управления и данных). Выбор страницы - регистром _REG_ADDR_STATUS (бит spi_mem_page).
"""

# --- Идентификация и сброс ---

# Идентификатор микросхемы (chip_id, всегда 0x61); в SPI - адрес 0x50, страница 0
_REG_ADDR_CHIP_ID = const(0xD0)
# Программный сброс: запись 0xB6 вызывает полный сброс датчика; в SPI - адрес 0x60, страница 0
_REG_ADDR_RESET = const(0xE0)
# Значение для программного сброса (soft reset word)
_SOFT_RESET_CMD = const(0xB6)

# --- Регистры состояния ---

# Статус измерения: new_data_0(7), gas_measuring(6), measuring(5), индекс газ-измерения <3:0>
_REG_ADDR_MEAS_STATUS_0 = const(0x1D)

# --- Регистры данных (только чтение) ---

# Старший байт сырого давления press_msb<7:0>; далее press_lsb(0x20) и press_xlsb<7:4>(0x21)
_REG_ADDR_PRESS_MSB = const(0x1F)
# Старший байт сырой температуры temp_msb<7:0>; далее temp_lsb(0x23) и temp_xlsb<7:4>(0x24)
_REG_ADDR_TEMP_MSB = const(0x22)
# Старший байт сырой влажности hum_msb<7:0>; далее hum_lsb(0x26)
_REG_ADDR_HUM_MSB = const(0x25)
# Старший байт сопротивления газового датчика gas_r<9:2> (gas_r_msb<7:0>)
_REG_ADDR_GAS_R_MSB = const(0x2A)
# Младший байт газового датчика: gas_r<1:0>(7:6), gas_valid_r(5), heat_stab_r(4), диапазон ADC <3:0>
_REG_ADDR_GAS_R_LSB = const(0x2B)

# --- Регистры управления ---

# Отключение нагревателя: heat_off(3) выключает подачу тока на нагревательную пластину
_REG_ADDR_CTRL_GAS_0 = const(0x70)
# Управление газ-измерением: run_gas(4) - разрешение измерения газа, nb_conv<3:0> - профиль нагревателя
_REG_ADDR_CTRL_GAS_1 = const(0x71)
# Разрешающая способность датчика влажности: oversampling osrs_h<2:0>
_REG_ADDR_CTRL_HUM = const(0x72)
# Управление измерением: osrs_t<2:0> (температура), osrs_p<4:2> (давление), mode<1:0> (режим)
_REG_ADDR_CTRL_MEAS = const(0x74)
# Конфигурация: коэффициент IIR-фильтра filter<4:2>, бит включения SPI 3-wire spi_3w_en(0)
_REG_ADDR_CONFIG = const(0x75)

# --- Профили нагревателя газового датчика ---
# Датчик хранит до 10 уставок нагревателя (номера 0..9), адреса - база + номер профиля.
# Начальный ток нагревателя профиля 0 (idac_heat_0<7:0>), мА = (код биты <7:1> + 1) / 8 - необязателен
_REG_ADDR_IDAC_HEAT_0 = const(0x50)
# Код сопротивления нагревателя профиля 0 (res_heat_0<7:0>) - задаёт целевую температуру
_REG_ADDR_RES_HEAT_0 = const(0x5A)
# Время нагрева профиля 0 (gas_wait_0<7:0>): биты <5:0> - длительность [мс], <7:6> - множитель 1/4/16/64
_REG_ADDR_GAS_WAIT_0 = const(0x64)

# --- Служебные калибровочные регистры (страница 1) ---
# Поправочный коэффициент сопротивления нагревателя res_heat_val<7:0> (знаковое, -128..127)
_REG_ADDR_RES_HEAT_VAL = const(0x00)
# Диапазон сопротивления нагревателя res_heat_range<5:4> - для пересчёта температуры в код res_heat_x
_REG_ADDR_RES_HEAT_RANGE = const(0x02)
# Ошибка переключения диапазона газового ADC range_switching_error<7:4> (знаковое 4-битное)
_REG_ADDR_RANGE_SWITCHING_ERROR = const(0x04)

# --- Калибровочные параметры ---
# Начальный адрес калибровочных параметров (par_t2, 0x8A..0xA0 и 0xE1..0xEE); карта в read_calibration_data
_REG_ADDR_CALIB_START = const(0x8A)
# par_h2 - старший байт (знаковый 12-бит: 0xE1 + <3:0> из 0xE2<7:4>)
_REG_ADDR_PAR_H2_MSB = const(0xE1)
# Общий байт старших разрядов: par_h1<11:8> в битах <3:0> и par_h2<3:0> в битах <7:4>
_REG_ADDR_PAR_H1_H2 = const(0xE2)
# par_h1 - младший байт (беззнаковый 12-бит: 0xE3 + <3:0> из 0xE2<3:0>)
_REG_ADDR_PAR_H1_LSB = const(0xE3)

#   Имена битовых полей конфигурационных регистров
_F_NAME_MODE = const('MODE')
_F_NAME_OVS_P = const('OVERSAMP_P')
_F_NAME_OVS_T = const('OVERSAMP_T')
_F_NAME_OVS_H = const('OVERSAMP_H')
_F_NAME_FLTR = const('FILTER')
_F_NAME_HEAT_OFF = const('HEAT_OFF')
_F_NAME_RUN_GAS = const('RUN_GAS')
_F_NAME_NB_CONV = const('NB_CONV')

#   Смещения в кэшах профилей нагревателя (bytearray из 30 байт):
#   [0..9] - idac_heat (0x50..0x59), [10..19] - res_heat (0x5A..0x63), [20..29] - gas_wait (0x64..0x6D)
_IDX_IDAC_HEAT = const(0)
_IDX_RES_HEAT = const(10)
_IDX_GAS_WAIT = const(20)

#   Описания битовых полей конфигурационных регистров.
#   description заполнено: это встроенная документация полей, доступная при отладке.
#   position: position.start - первый бит, position.stop - 1 - последний бит поля.
_CTRL_HUM_FIELDS = (
    bit_field_info(name=_F_NAME_OVS_H, position=range(0, 3), valid_values=range(6),
                   description="Передискретизация влажности: 0=skip, 1=x1, 2=x2, 3=x4, 4=x8, 5=x16"),
)
_CTRL_MEAS_FIELDS = (
    bit_field_info(name=_F_NAME_MODE, position=range(0, 2), valid_values=(0, 1),
                   description="Режим работы: 00=sleep, 01=forced; запись forced запускает измерение"),
    bit_field_info(name=_F_NAME_OVS_P, position=range(2, 5), valid_values=range(6),
                   description="Передискретизация давления: 0=skip, 1=x1, 2=x2, 3=x4, 4=x8, 5=x16"),
    bit_field_info(name=_F_NAME_OVS_T, position=range(5, 8), valid_values=range(6),
                   description="Передискретизация температуры: 0=skip, 1=x1, 2=x2, 3=x4, 4=x8, 5=x16"),
)
_CONFIG_FIELDS = (
    bit_field_info(name=_F_NAME_FLTR, position=range(2, 5), valid_values=range(8),
                   description="Коэффициент IIR-фильтра T и P: 0=off, 1=1, 2=3, 3=7, 4=15, 5=31, 6=63, 7=127"),
)
_CTRL_GAS_0_FIELDS = (
    bit_field_info(name=_F_NAME_HEAT_OFF, position=range(3, 4), valid_values=(0, 1),
                   description="Отключение нагревателя: 1 - ток на нагревательную пластину не подаётся"),
)
_CTRL_GAS_1_FIELDS = (
    bit_field_info(name=_F_NAME_NB_CONV, position=range(0, 4), valid_values=range(10),
                   description="Индекс набора настроек нагревателя (профиля) 0..9"),
    bit_field_info(name=_F_NAME_RUN_GAS, position=range(4, 5), valid_values=(0, 1),
                   description="Разрешение измерения газового датчика: 1 - включено"),
)

#   Таблицы из даташита (раздел 3.4.1) для расчёта сопротивления газового датчика.
#   gas_range 0..15 (читается из 0x2B<3:0>).
_LOOKUP_GAS_T1 = (2147483647, 2147483647, 2147483647, 2147483647, 2147483647, 212600881,
                  2147483647, 2130303777, 2147483647, 2147483647, 2143188679, 2136746228,
                  2147483647, 212600881, 2147483647, 2147483647)
_LOOKUP_GAS_T2 = (4096000000, 2048000000, 1024000000, 512000000, 255744255, 127110228,
                  64000000, 32258064, 16016016, 8455727, 4000000, 2000000,
                  1000000, 500000, 250000, 125000)

# для _get_3x_data:
_RESOL_MASK = (0x00, 0x10, 0x30, 0x70, 0xF0)
# для get_measure_duration:
_OSRS_TO_CYCLES = (0, 1, 2, 4, 8, 16)
_LOOKUP_GAS = (_LOOKUP_GAS_T1, _LOOKUP_GAS_T2)
_INF = float("inf")

class BME680(IBaseAirPresSensor, Iterator):
    """Class for work with Bosh BME680 sensor

    Соглашение: сеттеры конфигурации меняют только кэш битовых полей и _heater_pending!
    Физическая запись в регистры датчика происходит только в start_measurement()!
    """

    def __init__(self, adapter: I2cAdapter, address: int = 0x77) -> None:
        self._connection = DeviceEx(adapter=adapter, address=address, big_byte_order=False)
        # osrs_id = 0     относительная влажность
        # osrs_id = 1     давление
        # osrs_id = 2     температура
        self.osrs = bytearray(3)
        self.IIR_filter = 0
        self.mode = False
        self._i2c_mode = True
        self._calibration_data = array.array("l")  # signed long elements

        #   Хранилища битовых полей (кэш конфигурации), по одному на управляющий регистр
        self._ctrl_hum_fields = BitFields(fields_info=_CTRL_HUM_FIELDS)
        self._ctrl_fields = BitFields(fields_info=_CTRL_MEAS_FIELDS)
        self._config_fields = BitFields(fields_info=_CONFIG_FIELDS)
        self._ctrl_gas_0_fields = BitFields(fields_info=_CTRL_GAS_0_FIELDS)
        self._ctrl_gas_1_fields = BitFields(fields_info=_CTRL_GAS_1_FIELDS)
        #   Кэш байтовых регистров профилей нагревателя (0x50..0x6D) БЕЗ словарей:
        #   [0..9] - idac_heat, [10..19] - res_heat, [20..29] - gas_wait
        self._heater_regs = bytearray(30)       # значение, синхронизированное с железом
        self._heater_pending = bytearray(30)    # ожидающие физической записи значения
        #   бит i == 1 -> профиль i имеет ожидающую физическую запись
        self._heater_pending_mask = 0

        self.read_calibration_data()
        # for internal calculation
        self.t_fine = 0
        self.temp_comp = 0
        self._wait_time = 0
        # the heater range for gas calculation!
        self._res_heat_range = (self._read_register(_REG_ADDR_RES_HEAT_RANGE, 1)[0] & 0b00110000) >> 4
        unpck = self._connection.unpack
        # heater resistance correction factor
        b = self._read_register(_REG_ADDR_RES_HEAT_VAL, 1)
        self._res_heat_val = unpck("b", b)[0]
        # Read range switching error from register address 0x04 <7:4> (signed(!) 4 bit)
        b = self._read_register(_REG_ADDR_RANGE_SWITCHING_ERROR, 1)
        self.range_switching_error = unpck("b", b)[0] >> 4

        #   обновление кэша битовых полей значениями из регистров датчика
        self.refresh_config()

    # IDentifier
    def get_id(self) -> SensorID:
        """Возвращает идентификатор датчика. Правильное значение chip_id: 0x61"""
        _id = self._read_register(_REG_ADDR_CHIP_ID if self._i2c_mode else 0x50, 1)[0]
        return SensorID(_id, None, None, None)

    def soft_reset(self) -> None:
        """Software reset. Все регистры возвращаются к состоянию 'Reset state' -
        кэш битовых полей и профилей нагревателя перечитывается из датчика."""
        self._write_register(_REG_ADDR_RESET if self._i2c_mode else 0x60, _SOFT_RESET_CMD, 1)
        self._heater_pending_mask = 0
        self.refresh_config()

    #   Загрузка калибровки
    @staticmethod
    def _check_calibration_value(value: int, address: int) -> None:
        if value == 0xFFFF:  # value == 0x00 or
            raise ValueError(f"Invalid register value {hex(value)} by addr: {hex(address)}!")

    #   index   param_name
    #   0       par_t2      8       par_p7      16      par_h7
    #   1       par_t3      9       par_p8      17      par_t1
    #   2       par_p1      10      par_p9      18      par_g2
    #   3       par_p2      11      par_p10     19      par_g1
    #   4       par_p3      12      par_h3      20      par_g3
    #   5       par_p4      13      par_h4      21      par_h1
    #   6       par_p5      14      par_h5      22      par_h2
    #   7       par_p7 нет: 15      par_h6
    def get_calibration_data(self, *indices) -> int | iter:
        """возвращает калибровочный коэффициент по его индексу.
        returns the calibration coefficient by its index."""
        for idx in indices:
            check_value(idx, range(0, 23), f"Invalid index value: {idx}")
            yield self._calibration_data[idx]

    def read_calibration_data(self) -> int:
        """Read calibration data and store in array.
        Карта адресов: par_t2=0x8A, par_t3=0x8C, par_p1=0x8E, par_p2=0x90, par_p3=0x92,
        par_p4=0x94, par_p5=0x96, par_p7=0x98, par_p6=0x99, par_p8=0x9C, par_p9=0x9E,
        par_p10=0xA0, par_h3=0xE4, par_h4=0xE5, par_h5=0xE6, par_h6=0xE7, par_h7=0xE8,
        par_t1=0xE9, par_g2=0xEB, par_g1=0xED, par_g3=0xEE.
        Типы по даташиту: par_p4/par_p2/par_t2/par_p8/par_p9/par_g2 - знаковые 16-бит (h);
        par_p1/par_p5/par_t1 - беззнаковые 16-бит (H); par_h6/par_p10/par_g1 - беззнаковые 8-бит (B)."""
        if self._calibration_data:
            raise ValueError(f"calibration data array already filled!")
        address = _REG_ADDR_CALIB_START
        #   знак типа - по даташиту (структура чтения: тип, смещение до следующего параметра)
        tov = "hhHhhhhbbhhbbbbBbHhbb"  # типы: h=signed 16-bit, H=unsigned 16-bit, b=signed 8-bit, B=unsigned 8-bit
        # 68 - это прыжок через "дыру" в карте памяти калибровочных регистров (от 0xA0 к 0xE4).
        offset = 0, 2, 2, 2, 2, 2, 2, 2, 1, 3, 2, 2, 68, 1, 1, 1, 1, 1, 2, 2, 1
        for typ, offs in zip(tov, offset):
            address += offs
            size = struct.calcsize(typ)

            _REG_val = self._read_register(address, size)
            rv = self._connection.unpack(typ, _REG_val)[0]
            # check
            BME680._check_calibration_value(rv, address)
            self._calibration_data.append(rv)

        # par_h1 read !
        b = self._read_register(_REG_ADDR_PAR_H2_MSB, 3)  # read 0xE1, 0xE2, 0xE3
        rv = (b[2] << 4) | (b[1] & 0x0F)  # par_h1 - беззнаковый 12-бит
        BME680._check_calibration_value(rv, _REG_ADDR_PAR_H1_H2)
        self._calibration_data.append(rv)
        # par_h2 read ! - знаковый 12-бит, нужно знаковое расширение
        rv = (b[0] << 4) | ((b[1] & 0xF0) >> 4)  # par_h2
        if rv > 0x7FF:
            rv -= 0x1000
        BME680._check_calibration_value(rv & 0xFFF, _REG_ADDR_PAR_H1_LSB)
        self._calibration_data.append(rv)

        return len(self._calibration_data)

    @staticmethod
    def get_array_item(reg_id: int, index: int) -> int:
        """Возвращает целое из массива постоянных, который описан производителем датчика (Bosh).
        Таблицы из раздела 3.4.1 даташита (см. _LOOKUP_GAS_T1/_LOOKUP_GAS_T2).
        reg_id = 0, from const_array1_int,
        reg_id = 1, from const_array2_int.
        index must be in range 0..15 (range(16))"""
        # check_value(reg_id, range(2), f"Invalid id value: {reg_id}")
        # check_value(index, range(16), f"Invalid index value: {index}")
        return (_LOOKUP_GAS_T1, _LOOKUP_GAS_T2)[reg_id][index]

    @staticmethod
    def _get_raw_wt(val: int) -> tuple[int, int]:
        """
        Return raw wait time for write in register (multiplier_code, value_in_ms)
        :param val: 0..4032 [ms] wait time for gas sensor setpoint
        :return: tuple(multiplier_code (0=x1, 1=x4, 2=x16, 3=x64), value_in_ms)
        """
        for i in range(4):
            v = val // (4 ** i)
            if v <= 63:
                return i, v  # Возвращаю код множителя i и значение в виде кортежа
        return 3, val // 64  # Откат на случай выхода за границы

    def _get_temp_to_res_heat(self, temperature: float | int, ambient_temperature: float | int = 21.0) -> int:
        """Преобразует температуру (диапазон 200..400 гр. Ц.), до которой нагреется пластина датчика в значение,
        записываемое в регистр датчика.
        Возвращает значение, которое нужно записать в регистр res_heat_x"""
        target_temp, amb_temp = int(temperature), int(ambient_temperature)
        check_value(target_temp, range(200, 401), f"Invalid temperature value: {target_temp} гр. Ц.")
        check_value(amb_temp, range(-40, 86),
                    f"Invalid ambient temperature value: {amb_temp} гр. Ц.")
        # calc - формула раздела 8.2 даташита (float-версия API Bosch)
        cd = self._calibration_data
        par_g1, par_g2, par_g3 = cd[19], cd[18], cd[20]
        var1 = 49 + 0.0625 * par_g1
        var2 = 1.52587890625e-08 * par_g2 + 0.00235
        var3 = 0.0009765625 * par_g3
        var4 = var1 * (1 + (var2 * target_temp))
        var5 = var4 + (var3 * amb_temp)  # !
        res_heat_x = (3.4 * ((var5 * (4 / (4 + self._res_heat_range)) * (1 / (1 + (self._res_heat_val * 0.002)))) - 25))
        #
        return int(res_heat_x)

    @staticmethod
    def _check_gas_id(gas_id: int) -> int:
        return check_value(gas_id, range(10), f"Invalid id value: {gas_id}")

    # BaseSensor
    def _read_register(self, reg_addr: int, bytes_count: int = 2) -> bytes:
        """считывает из регистра датчика значение.
        bytes_count - размер значения в байтах"""
        return self._connection.read_reg(reg_addr, bytes_count)

    # BaseSensor
    def _write_register(self, reg_addr: int, value: int | bytes | bytearray, bytes_count: int = 2) -> int:
        """записывает данные value в датчик, по адресу reg_addr.
        bytes_count - кол-во записываемых данных"""
        return self._connection.write_reg(reg_addr, value, bytes_count)

    #   Работа с регистрами
    def _set_get_reg8(self, addr: int, value: int | None = None) -> int:
        """Читает и/или записывает 8-битный регистр.
        value is None -> чтение; value is not None -> запись."""
        if value is None:
            return self._read_register(addr, 1)[0]
        self._write_register(addr, value, 1)
        return value

    def set_get_ctrl_hum(self, value: int | None = None) -> int:
        """Читает и/или записывает регистр CTRL_HUM (0x72). Кэш синхронизируется с железом."""
        res = self._set_get_reg8(_REG_ADDR_CTRL_HUM, value)
        self._ctrl_hum_fields.source = res
        return res

    def set_get_ctrl_meas(self, value: int | None = None) -> int:
        """Читает и/или записывает регистр CTRL_MEAS (0x74). Кэш синхронизируется с железом.
        ВНИМАНИЕ: запись с mode=Forced запускает измерение -
        вызывается только из start_measurement()!"""
        res = self._set_get_reg8(_REG_ADDR_CTRL_MEAS, value)
        self._ctrl_fields.source = res
        return res

    def set_get_config(self, value: int | None = None) -> int:
        """Читает и/или записывает регистр CONFIG (0x75). Кэш синхронизируется с железом."""
        res = self._set_get_reg8(_REG_ADDR_CONFIG, value)
        self._config_fields.source = res
        return res

    def set_get_ctrl_gas_0(self, value: int | None = None) -> int:
        """Читает и/или записывает регистр CTRL_GAS_0 (0x70). Кэш синхронизируется с железом.
        Отключите ток, подаваемый на нагреватель, установив бит 3 в единицу."""
        res = self._set_get_reg8(_REG_ADDR_CTRL_GAS_0, value)
        self._ctrl_gas_0_fields.source = res
        return res

    def set_get_ctrl_gas_1(self, value: int | None = None) -> int:
        """Читает и/или записывает регистр CTRL_GAS_1 (0x71). Кэш синхронизируется с железом."""
        res = self._set_get_reg8(_REG_ADDR_CTRL_GAS_1, value)
        self._ctrl_gas_1_fields.source = res
        return res

    def set_get_heater_reg(self, addr: int, value: int | None = None) -> int:
        """Читает и/или записывает байтовый регистр профиля нагревателя (idac/res_heat/gas_wait).
        Кэш self._heater_regs синхронизируется с железом.
        ПРИМЕЧАНИЕ: это прямой доступ, в обход отложенной записи!"""
        idx = addr - _REG_ADDR_IDAC_HEAT_0
        if 0 > idx or idx >= 30:
            raise ValueError(f"Invalid heater register addr: {hex(addr)}")
        if value is None:
            val = self._read_register(addr, 1)[0]
            self._heater_regs[idx] = val
            return val
        self._write_register(addr, value, 1)
        self._heater_regs[idx] = value
        return value

    @staticmethod
    def _set_field(dst: BitFields, value: int, field_name: str | None = None) -> int:
        """Устанавливает значение поля, value, по его имени, field_name, в хранилище dst.
        Если field_name is None, будет установлено сырое (не обработанное) значение регистра.
        Возвращает сырое (не обработанное) значение регистра из хранилища!"""
        if field_name is None:
            dst.source = value
        else:
            dst.set_field_value(value=value, field=field_name)
        return dst.source

    @staticmethod
    def _get_field(src: BitFields, field_name: str | None = None) -> int | bool:
        """Возвращает значение поля по его имени, field_name, из хранилища src.
        Если field_name is None, возвращает сырое значение регистра из хранилища."""
        if field_name is None:
            return src.source
        return src.get_field_value(field_name=field_name)

    def _get_bitfield(self, field_name: str) -> BitFields:
        """Возвращает хранилище битовых полей (BitFields) регистра, к которому относится поле.
        Без словарей: выбор по прямому сравнению с константами имён полей.
        Имена полей уникальны между всеми конфигурационными регистрами датчика."""
        if _F_NAME_OVS_H == field_name:
            return self._ctrl_hum_fields
        if _F_NAME_MODE == field_name or _F_NAME_OVS_P == field_name or _F_NAME_OVS_T == field_name:
            return self._ctrl_fields
        if _F_NAME_FLTR == field_name:
            return self._config_fields
        if _F_NAME_HEAT_OFF == field_name:
            return self._ctrl_gas_0_fields
        if _F_NAME_RUN_GAS == field_name or _F_NAME_NB_CONV == field_name:
            return self._ctrl_gas_1_fields
        raise ValueError(f"Поле с именем {field_name} не существует!")

    def get_field(self, field_name: str | None = None) -> int | bool:
        """Возвращает значение битового поля по имени из кэша соответствующего регистра.
        Если field_name is None, возвращает сырое (не обработанное) значение главного регистра ctrl_meas."""
        if field_name is None:
            return self._ctrl_fields.source
        return BME680._get_field(self._get_bitfield(field_name), field_name)

    def set_field(self, value: int, field_name: str | None = None) -> int:
        """Устанавливает значение поля, value, по его имени в кэше соответствующего регистра.
        ФИЗИЧЕСКОЙ ЗАПИСИ НЕТ! Она выполняется только в start_measurement()!
        Если field_name is None, будет установлено сырое (не обработанное) значение главного регистра ctrl_meas.
        Возвращает сырое (не обработанное) значение регистра из кэша."""
        if field_name is None:
            self._ctrl_fields.source = value
            return value
        return BME680._set_field(self._get_bitfield(field_name), value, field_name)

    #   Конфигурация: приватные методы. Меняют только кэш битовых полей!
    def _set_osrs(self, osrs_id: int, osrs_value: int = 2) -> None:
        """Устанавливает значение передискретизации для:
        osrs_id = 0     относительная влажность
        osrs_id = 1     давление
        osrs_id = 2     температура

        Установи osrs_value в 0 для пропуска измерения параметра!
        Всегда измеряйте температуру воздуха! Не пропускайте измерение температуры воздуха!"""
        check_value(osrs_id, range(3), f"Invalid osrs_id value: {osrs_id}")
        check_value(osrs_value, range(6), f"Invalid osrs_value value: {osrs_value}")
        self.set_field(osrs_value, field_name=(_F_NAME_OVS_H, _F_NAME_OVS_P, _F_NAME_OVS_T)[osrs_id])
        self.osrs[osrs_id] = osrs_value

    def _get_osrs(self, osrs_id: int) -> int:
        """Возвращает значение передискретизации.
        osrs_id = 0     относительная влажность
        osrs_id = 1     давление
        osrs_id = 2     температура"""
        check_value(osrs_id, range(3), f"Invalid osrs_id value: {osrs_id}")
        return int(self.get_field(field_name=(_F_NAME_OVS_H, _F_NAME_OVS_P, _F_NAME_OVS_T)[osrs_id]))

    def set_oversamplings(self, osrs_temp: int = 2, osrs_hum: int = 1, osrs_press: int = 1) -> None:
        """Именно в такой последовательности нужно заполнять кэш полей датчика.
        Смотри '3.2.1 Быстрый старт' в документации!"""
        self._set_osrs(0, osrs_hum)  # относительная влажность
        self._set_osrs(2, osrs_temp)  # температура
        self._set_osrs(1, osrs_press)  # атмосферное давление

    def set_iir_coeff(self, coeff: int = 2) -> None:
        """Записывает коэффициент IIR-фильтра в кэш регистра config.
        Фильтр общий для температуры и давления; на влажность и газ не действует.
        coeff: 0 = выкл, 1 = 1, 2 = 3, 3 = 7, 4 = 15, 5 = 31, 6 = 63, 7 = 127."""
        check_value(coeff, range(8), f"Invalid iir coefficient value: {coeff}")
        self.set_field(coeff, field_name=_F_NAME_FLTR)
        self.IIR_filter = coeff

    def get_iir_filter(self) -> int:
        """Возвращает текущий коэффициент IIR-фильтра из кэша регистра config."""
        return int(self.get_field(field_name=_F_NAME_FLTR))

    #   интерфейс IBMPCommon
    def get_calibration(self, index: int | None) -> int:
        """Интерфейсный метод (IBMPCommon).
        Возвращает калибровочный коэффициент по индексу.
        Если index is None, возвращает количество калибровочных коэффициентов."""
        if index is None:
            return len(self._calibration_data)
        check_value(index, range(len(self._calibration_data)),
                    f"index должен быть в диапазоне 0..{len(self._calibration_data) - 1}.")
        return self._calibration_data[index]

    def _set_oversampling(self, temp: int | None = None, press: int | None = None) -> None | OversamplingCoeff:
        """Интерфейсный метод (IBMPCommon), соглашение см. в bmp_common.py:
        оба аргумента None -> геттер: OversamplingCoeff(temperature, press)
        хотя бы один не None -> сеттер: вернуть None.
        Влажность интерфейсом не охвачена: используйте _set_osrs(0, ...) или _set_oversamplings().
        Меняет только кэш! Физическая запись - в start_measurement()."""
        if temp is None and press is None:
            return OversamplingCoeff(temperature=self._get_osrs(2), pressure=self._get_osrs(1))
        if temp is not None:
            self._set_osrs(2, temp)
        if press is not None:
            self._set_osrs(1, press)
        return None

    def set_iir_filter(self, temp: int | None = None, press: int | None = None) -> tuple[int, int]:
        """Интерфейсный метод (IBMPCommon).
        У BME680 один IIR-фильтр на температуру и давление одновременно,
        поэтому temp и press всегда получают один и тот же коэффициент.
        Оба None -> (temp_iir, press_iir) из кэша; иначе -> запись в кэш и подтверждение."""
        if temp is None and press is None:
            val = self.get_iir_filter()
            return val, val
        coeff: int = temp if temp is not None else press
        self.set_iir_coeff(coeff)
        val = self.get_iir_filter()
        return val, val

    def set_channels(self, temp_en: bool | None = None, press_en: bool | None = None) -> None | MeasChannels:
        """Интерфейсный метод (IBMPCommon).
        Канал 'включён' = ненулевой oversampling (0 у BME680 = пропуск измерения).
        При включении канала передискретизация устанавливается в x1.
        Меняет только кэш! Физическая запись - в start_measurement()."""
        if temp_en is None and press_en is None:
            return MeasChannels(0 != self._get_osrs(2), 0 != self._get_osrs(1))
        if temp_en is not None:
            self._set_osrs(2, int(bool(temp_en)))
        if press_en is not None:
            self._set_osrs(1, int(bool(press_en)))
        return None

    def refresh_config(self) -> None:
        """Интерфейсный метод (IBMPCommon).
        Перечитывает все конфигурационные регистры датчика во внутренний кэш."""
        self.set_get_ctrl_hum()
        self.set_get_ctrl_meas()
        self.set_get_config()
        self.set_get_ctrl_gas_0()
        self.set_get_ctrl_gas_1()
        #   байтовые регистры профилей нагревателя 0x50..0x6D лежат подряд - читаем одним пакетом
        block = self._read_register(_REG_ADDR_IDAC_HEAT_0, 30)
        for i in range(30):
            self._heater_regs[i] = block[i]
        self._heater_pending_mask = 0
        #   синхронизация зеркал для внутренних расчётов (_get_3x_data, get_measure_duration)
        self.osrs[0] = self._get_osrs(0)
        self.osrs[1] = self._get_osrs(1)
        self.osrs[2] = self._get_osrs(2)
        self.IIR_filter = self.get_iir_filter()
        self.mode = SensorMode.FORCED == int(self.get_field(field_name=_F_NAME_MODE))

    def set_power_mode(self, value: int | None = None) -> int:
        """Интерфейсный метод (IBMPCommon). 0=Sleep, 1=Forced.
        value is None -> возвращает текущий режим из кэша.
        SensorMode.FORCED эквивалентен вызову start_measurement()!
        Запись в регистр ctrl_meas происходит только в start_measurement()!"""
        if value is None:
            return int(self.get_field(field_name=_F_NAME_MODE))
        check_value(value, range(2), f"Неверное значение режима: {value}")
        if SensorMode.FORCED == value:
            self.start_measurement()
        else:
            #   отдельная запись sleep не требуется: после forced-цикла датчик сам
            #   возвращается в сон (раздел 3.1 даташита). Фиксируем факт в кэше.
            self.set_field(SensorMode.SLEEP, field_name=_F_NAME_MODE)
            self.mode = False
        return value

    def set_sampling_period(self, value: int | None = None) -> int:
        """Интерфейсный метод (IBMPCommon).
        У BME680 нет режима Normal и регистра периода дискретизации: измерения запускаются
        по одному вызовом start_measurement(), период задаёт вызывающий код.
        Аргумент value игнорируется. Возвращает фактический период дискретизации в [мс]."""
        return self.get_measure_duration() // 1000

    #   GAS - нагреватель газового датчика. Все сеттеры меняют только кэш!
    def _heater_set_current(self, gas_id: int, current: int) -> None:
        """Устанавливает стартовый ток нагревателя в [mA] в кэш профиля gas_id.
        В процессе измерения контроллер датчика сам адаптирует ток нагревателя!
        :param current: 0..15 [mA]
        :param gas_id: 0..9"""
        BME680._check_gas_id(gas_id)
        check_value(current, range(17), f"Invalid current value: {current}")
        # transform from [mA] to raw code: bits <7:1>, bit 0 unused
        raw_curr = (current << 3) - 1
        idx = _IDX_IDAC_HEAT + gas_id
        self._heater_pending[idx] = (raw_curr << 1) & 0xFF
        self._heater_pending_mask |= 1 << idx

    def _heater_set_resistance(self, gas_id: int, ambient_temperature: int | float,
                               hot_plate_temperature: int | float = 300) -> None:
        """Устанавливает в кэш профиля gas_id код целевого сопротивления нагревателя.
        :param gas_id: 0..9
        :param ambient_temperature: air ambient temperature
        :param hot_plate_temperature: hot plate temperature set point

        Используется метод _get_temp_to_res_heat"""
        BME680._check_gas_id(gas_id)
        res = self._get_temp_to_res_heat(hot_plate_temperature, ambient_temperature)
        idx = _IDX_RES_HEAT + gas_id
        self._heater_pending[idx] = res
        self._heater_pending_mask |= 1 << idx

    def _heater_set_wait_time(self, gas_id: int, wait_time: int) -> int:
        """Устанавливает в кэш профиля gas_id длительность нагрева.
        :param gas_id: 0..9
        :param wait_time: 0..4032 [ms]
        :return: wait time in [ms]
        """
        BME680._check_gas_id(gas_id)
        check_value(wait_time, range(4033), f"Invalid wait time value: {wait_time}")

        # Получаю mult_code (0..3) и val_ms
        mult_code, val_ms = BME680._get_raw_wt(wait_time)

        # Вычисляю реальное время ожидания в мс.
        self._wait_time = (4 ** mult_code) * val_ms

        idx = _IDX_GAS_WAIT + gas_id
        # Формирую байт: старшие 2 бита - код множителя, младшие 6 бит - значение
        self._heater_pending[idx] = (mult_code << 6) | val_ms
        self._heater_pending_mask |= 1 << idx
        #
        return self._wait_time

    def heater_set_point(self, gas_id: int, current: int, wait_time: int,
                          hot_plate_temperature: int | float = 300) -> None:
        """Устанавливает в кэш профиля gas_id стартовый ток, сопротивление и время нагрева.
        :param gas_id: 0..9
        :param current: 0..15 [mA]
        :param hot_plate_temperature: hot plate target temperature for heat
        :param wait_time: 0..4032 [ms]"""
        self._heater_set_current(gas_id, current)
        self._heater_set_resistance(gas_id, self.temp_comp, int(hot_plate_temperature))
        self._heater_set_wait_time(gas_id, wait_time)

    def heater_enable_set_point(self, gas_id: int, run_gas_conversion: bool) -> None:
        """Выбирает профиль нагревателя gas_id (nb_conv) для следующего измерения газа
        и разрешает (run_gas_conversion=True) измерение газа (run_gas). Меняет только кэш!"""
        BME680._check_gas_id(gas_id)
        self.set_field(gas_id, field_name=_F_NAME_NB_CONV)
        self.set_field(int(bool(run_gas_conversion)), field_name=_F_NAME_RUN_GAS)

    def _heater_on(self, on: bool) -> None:
        """Turn on/off current injected to heater. Меняет только кэш!"""
        self.set_field(int(not on), field_name=_F_NAME_HEAT_OFF)

    def heater_disable(self) -> None:
        """Отключает нагреватель газового датчика:
        1. сбрасывает бит run_gas (0x71<4>) в 0 - газовая фаза TPHG-цикла не запустится;
        2. устанавливает бит heat_off (0x70<3>) в 1 - ток на нагревательную пластину не подаётся,
           даже если газовая фаза будет запущена (защита при сбоях контроля пластины).
        После этого измеряются только T/P/H; поля gas_r, gas_valid_r, heat_stab_r
        перестают обновляться (см. разделы 3.3.5 и 5.3.3 даташита BST-BME680-DS001).
        Меняет только кэш! Физическая запись происходит при вызове start_measurement()!"""
        self.set_field(0, field_name=_F_NAME_RUN_GAS)
        self.set_field(1, field_name=_F_NAME_HEAT_OFF)

    def heater_enable(self) -> None:
        """Включает нагреватель в работу: бит run_gas (0x71<4>) = 1, бит heat_off (0x70<3>) = 0.
        Не изменяет выбранный профиль нагревателя nb_conv в кэше - повторная настройка через heater_set_point() перед включением не нужна.
        Меняет только кэш! Физическая запись происходит при вызове start_measurement()!"""
        self.set_field(1, field_name=_F_NAME_RUN_GAS)
        self.set_field(0, field_name=_F_NAME_HEAT_OFF)

    # Data registers
    def _get_3x_data(self, start_addr: int) -> int:
        # osrs_id = 1   atmosphere air pressure
        # osrs_id = 2   temperature
        # 16 + (osrs_t(p) - 1) bit resolution. xlsb
        # check_value(start_addr, (_REG_ADDR_PRESS_MSB, _REG_ADDR_TEMP_MSB),
        #             f"Invalid start addr value: {start_addr}")
        osrs_id = 1 if _REG_ADDR_PRESS_MSB == start_addr else 2

        if 0x00 == self.osrs[osrs_id]:
            return 0x8000  # measuring skipped!!!
        curr_resol = self.osrs[osrs_id] - 1  # + 16 !
        if 0 != self.IIR_filter:  # 20 bit resolution
            curr_resol = 4
        msb, lsb, xlsb = self._read_register(start_addr, 3)
        return (msb << (8 + curr_resol)) | (lsb << curr_resol) | ((xlsb & _RESOL_MASK[curr_resol]) >> 4)

    def _get_press(self) -> int:
        """return raw pressure"""
        return self._get_3x_data(_REG_ADDR_PRESS_MSB)

    def _get_temp(self) -> int:
        """return raw temperature
        - When the IIR filter is enabled, the temperature resolution is 20 bit
        - When the IIR filter is disabled, the temperature resolution is 16 + (osrs_t - 1) bit,
            e.g. 18 bit when osrs_t is set to '3'"""
        return self._get_3x_data(_REG_ADDR_TEMP_MSB)

    def _get_hum(self) -> int:
        """return raw humidity"""
        b = self._read_register(_REG_ADDR_HUM_MSB, 2)
        return (b[0] << 8) | b[1]

    def _get_gas_resistance_data(self) -> tuple:
        """Return (range_of_measured_gas_sensor_resistance, gas_sensor_resistance_data)"""
        msb, lsb = self._read_register(_REG_ADDR_GAS_R_MSB, 2)
        return lsb & 0x0F, (msb << 2) | ((lsb & 0xC0) >> 6)

    def get_gas_meas_status(self) -> tuple:
        """Return tuple(new_data_flag, Gas_measuring_status_flag, Measuring_status_flag, Gas_measurement_index)"""
        _REG_val = self._read_register(_REG_ADDR_MEAS_STATUS_0, 1)[0]
        # new_data_flag, Gas_measuring_status_flag, Measuring_status_flag, Gas_measurement_index
        return bool(_REG_val & 0x80), bool(_REG_val & 0x40), bool(_REG_val & 0x20), _REG_val & 0x0F

    def get_gas_valid_status(self) -> tuple:
        """Return tuple(gas_valid_r, heat_stab_r).
        A real gas conversion (i.e., not a dummy one) is indicated by the gas_valid_r status register.
        Heater temperature stability for target heater resistance is indicated heat_stab_x status bits."""
        _REG_val = self._read_register(_REG_ADDR_GAS_R_LSB, 1)[0]
        # gas_valid_r, heat_stab_r
        return bool(_REG_val & 0x20), bool(_REG_val & 0x10)

    #   интерфейс IBaseSensorEx
    def get_data_status(self, raw: bool = True):
        """Интерфейсный метод (IBaseSensorEx). Состояние готовности данных.
        raw=True: сырое (не обработанное) значение регистра статуса измерения 0x1D.
        raw=False: кортеж get_gas_meas_status():
        (new_data_flag, Gas_measuring_status_flag, Measuring_status_flag, Gas_measurement_index)"""
        if raw:
            return self._read_register(_REG_ADDR_MEAS_STATUS_0, 1)[0]
        return self.get_gas_meas_status()

    def is_data_ready(self) -> bool:
        """Интерфейсный метод (IBaseAirPresSensor).
        Возвращает True, когда цикл измерения завершён и данные готовы к чтению
        (бит new_data_0 регистра статуса измерения 0x1D)."""
        return bool(self._read_register(_REG_ADDR_MEAS_STATUS_0, 1)[0] & 0x80)

    def get_temperature(self) -> float:
        """Возвращает температуру окружающей среды в градусах Цельсия.
        Вызов метода обязателен! Вызывать первым до вызова get_pressure, get_humidity!
        Returns the ambient temperature in degrees Celsius."""
        raw = self._get_temp()
        # 17, 0, 1: par_t1, par_t2, par_t3
        cd = self._calibration_data
        tt0, tt1, tt2 = cd[17], cd[0], cd[1]
        var1 = tt1 * (6.103515625e-05 * raw - 0.0009765625 * tt0)
        x = 7.62939453125e-06 * raw - 0.0001220703125 * tt0
        var2 = 16 * tt2 * x * x
        tmp = var1 + var2
        self.t_fine = tmp
        self.temp_comp = 0.0001953125 * tmp
        return self.temp_comp

    def get_pressure(self) -> float:
        """Возвращает давление воздуха окружающей среды в паскалях.
        Returns the barometric pressure in Pascals."""
        raw = self._get_press()
        cd = self._calibration_data
        par_p1, par_p2, par_p3, par_p4 = cd[2], cd[3], cd[4], cd[5]
        par_p5, par_p6, par_p7, par_p8, par_p9, par_p10 = cd[6], cd[8], cd[7], cd[9], cd[10], cd[11]

        var1 = (0.5 * self.t_fine) - 64000
        var2 = 7.62939453125e-06 * var1 * var1 * par_p6
        var2 = var2 + 2 * var1 * par_p5
        var2 = 0.25 * var2 + par_p4 * 65536
        var1 = (((par_p3 * var1 * var1) * 6.103515625e-05) + (par_p2 * var1)) * 1.9073486328125e-06
        var1 = (1 + (3.0517578125e-05 * var1)) * par_p1
        press_comp = 1048576 - raw
        press_comp = ((press_comp - (var2 / 4096)) * 6250) / var1
        var1 = 4.656612873077393e-10 * par_p9 * press_comp * press_comp
        var2 = 3.0517578125e-05 * press_comp * par_p8
        x = 0.00390625 * press_comp
        var3 = 7.62939453125e-06 * x * x * x * par_p10
        press_comp = press_comp + 0.0625 * (var1 + var2 + var3 + (par_p7 * 128))

        return press_comp

    def get_humidity(self) -> float:
        """Возвращает влажность окружающего воздуха в процентах.
        Returns the ambient humidity in percent."""
        raw = self._get_hum()
        cd = self._calibration_data
        par_h1, par_h2, par_h3, par_h4 = cd[21], cd[22], cd[12], cd[13]
        par_h5, par_h6, par_h7 = cd[14], cd[15], cd[16]
        #
        tc = self.temp_comp
        var1 = raw - 16 * par_h1 - 0.5 * par_h3 * tc
        var2 = var1 * (3.814697265625e-06 * par_h2 * (1 + (6.103515625e-05 * par_h4 * tc) + (9.5367431640625e-07 * par_h5 * tc * tc)))
        var3, var4 = 6.103515625e-05 * par_h6, 4.76837158203125e-07 * par_h7
        return var2 + (var3 + var4 * tc) * var2 * var2

    def get_gas(self) -> float:
        """Возвращает скомпенсированное сопротивление газового датчика в Омах.
        Return compensated gas sensor resistance output data in Ohms"""
        gas_adc_range, adc_raw = self._get_gas_resistance_data()
        var1 = (1340 + 5 * self.range_switching_error) * self.get_array_item(0, gas_adc_range) >> 16
        var2 = (adc_raw << 15) - (1 << 24) + var1

        if var2 <= 0:
            return _INF  # возвращаю inf, если данные неверны

        gas_res = (((self.get_array_item(1, gas_adc_range) * var1) >> 9) + (var2 >> 1)) / var2

        if gas_res <= 0:
            return _INF

        return gas_res

    def get_measure_duration(self, include_wait_time: bool = False) -> int:
        """Return sensor measure duration in microsecond [us]"""
        # oversample_to_meas_cycles = 0, 1, 2, 4, 8, 16

        meas_cycles = _OSRS_TO_CYCLES[self.osrs[2]]  # temperature oversample
        meas_cycles += _OSRS_TO_CYCLES[self.osrs[1]]  # pressure
        meas_cycles += _OSRS_TO_CYCLES[self.osrs[0]]  # relative humidity

        # TPH measurement duration
        meas_dur = meas_cycles * 1963
        meas_dur += 477 * 4  # TPH switching duration
        meas_dur += 477 * 5  # Gas measurement duration
        meas_dur += 1000
        #
        if include_wait_time:
            return meas_dur + 1000 * self._wait_time
        return meas_dur

    def __iter__(self):
        return self

    # osrs_id = 0     относительная влажность
    # osrs_id = 1     давление
    # osrs_id = 2     температура
    def __next__(self) -> tuple:
        """Iterator support"""
        lst = [_INF, _INF, _INF, _INF]
        #
        t = self.get_temperature()
        #
        if self.osrs[0]: lst[0] = self.get_humidity()
        if self.osrs[1]: lst[1] = self.get_pressure()
        lst[2] = t
        #
        gas_valid, heat_stab = self.get_gas_valid_status()
        if gas_valid and heat_stab:
            lst[3] = self.get_gas()
        return tuple(lst)

    #   интерфейс IBaseSensorEx
    def get_conversion_cycle_time(self) -> int:
        """Интерфейсный метод (IBaseSensorEx).
        Возвращает время преобразования сигнала в цифровой код для текущих настроек
        датчика, в микросекундах [мкс]. При изменении настроек следует заново вызвать метод!"""
        return self.get_measure_duration()

    def start_measurement(self) -> None:
        """Настраивает параметры датчика и запускает процесс измерения.
        Единственное место драйвера, где выполняется физическая запись
        в регистры настроек!

        1. Физическая запись изменений в профили нагревателя (если они были).
        2. Запись управляющих регистров в порядке '3.2.1 Быстрый старт' даташита:
           все конфигурационные регистры - до ctrl_meas.
        3. Запись ctrl_meas - последней: mode=Forced запускает измерение!
        4. После forced-цикла датчик сам возвращается в сон -
           кэш приводится к фактическому состоянию железа."""
        #   1. ожидающие записи в профили нагревателя (idac/res_heat/gas_wait)
        mask = self._heater_pending_mask
        addr = _REG_ADDR_IDAC_HEAT_0
        #
        for idx in range(30):
            if mask & 1:
                self._write_register(addr, self._heater_pending[idx], 1)
                self._heater_regs[idx] = self._heater_pending[idx]
            mask >>= 1
            addr += 1
        self._heater_pending_mask = 0
        #   2. управляющие регистры: всё до ctrl_meas
        self._write_register(_REG_ADDR_CTRL_GAS_0, self._ctrl_gas_0_fields.source, 1)
        self._write_register(_REG_ADDR_CTRL_GAS_1, self._ctrl_gas_1_fields.source, 1)
        self._write_register(_REG_ADDR_CTRL_HUM, self._ctrl_hum_fields.source, 1)
        self._write_register(_REG_ADDR_CONFIG, self._config_fields.source, 1)
        #   3. ctrl_meas - последним: запись с mode=Forced запускает измерение!
        self._ctrl_fields.set_field_value(SensorMode.FORCED, field=_F_NAME_MODE)
        self._write_register(_REG_ADDR_CTRL_MEAS, self._ctrl_fields.source, 1)
        #   4. датчик сам вернётся в sleep после forced-цикла - кэш = фактическому железу
        self._ctrl_fields.set_field_value(SensorMode.SLEEP, field=_F_NAME_MODE)
        self.mode = False

    def get_measurement_value(self, value_index: int | None):
        """Интерфейсный метод (IBaseSensorEx).
        Возвращает измеренное датчиком значение по индексу:
        0 - температура [гр. Ц.], 1 - давление [Па], 2 - влажность [%], 3 - газ [Ом].
        value_index=None -> кортеж значений всех включённых каналов, как в __next__()."""
        if value_index is None:
            return self.__next__()
        check_value(value_index, range(4), f"Invalid value_index: {value_index}")
        return (self.get_temperature, self.get_pressure, self.get_humidity, self.get_gas)[value_index]()

    def is_single_shot_mode(self) -> bool:
        """Интерфейсный метод (IBaseSensorEx). Возвращает Истина, когда датчик находится
        в режиме однократных измерений, каждое из которых запускается методом start_measurement.
        BME680 работает только в режиме Forced!"""
        return True

    def is_continuously_mode(self) -> bool:
        """Интерфейсный метод (IBaseSensorEx). Возвращает Истина, когда датчик находится
        в режиме многократных измерений, производимых автоматически. У BME680 нет такого режима."""
        return False

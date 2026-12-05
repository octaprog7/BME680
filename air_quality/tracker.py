# MIT license
# Copyright (c) 2022-2026 Roman Shevchik
"""
Трекер относительного индекса качества воздуха (AQI, Air Quality Index)
для датчика BME680. Основан на алгоритме raspi-bme680-AQI, адаптирован
для MicroPython.

ВАЖНО: это НЕ Bosch BSEC AQI (шкала 0..500). Это относительный индекс
0..100 %, где чем выше число, тем чище воздух.

Индекс:
  - относительный: сравнивает текущий воздух с эталоном, который датчик
    запомнил во время калибровки;
  - инвертирован относительно EPA AQI и Bosch BSEC IAQ (там 0..500 и чем
    выше, тем хуже);
  - формула: air_quality = 100 * min((comp_gas / gas_baseline)^2, 1.0).

Шкала значений:
  - 90..100 % - чистый воздух (нормальные колебания влажности/температуры);
  - 70..89 %  - легкое загрязнение (готовка, слабый бытовой запах);
  - 40..69 %  - заметное загрязнение (духи, лак, табачный дым);
  - 0..39 %   - критическое загрязнение (растворители, бензин, гарь).

Почему свой код, а не BSEC (закрытая библиотека Bosch):
  - закрытый исходный код: поставляется только в виде скомпилированных
    бинарников (.a/.o) под конкретные архитектуры;
  - сложная интеграция в MicroPython: нужна C-обертка (FFI) и сборка
    прошивки;
  - архитектурные ограничения: бинарники под конкретные ядра (ARM Cortex-M4,
    ESP32 через ESP-IDF);
  - лицензирование: для коммерческого использования нужна регистрация
    и соглашение Bosch;
  - ресурсы: заметный расход RAM и Flash, критичный для бюджетных MCU.

Что дает BSEC (для сравнения): IAQ 0..500, eCO2 в ppm, bVOC в ppm и
автоматическую компенсацию дрейфа. Настоящего датчика CO2 у BME680 нет,
поэтому eCO2 и bVOC у BSEC косвенные (по летучим соединениям).

Ограничения прибора:
  1. Индекс относительный: он не измеряет ppm (CO2 или VOC). Первый запуск
     обязательно должен проходить в проветренном помещении, чтобы задать
     эталон чистоты.
  2. Эффект привыкания: эталон - скользящее среднее за окно
     (_MAX_CALIBRATION_SIZE * gas_recal_period циклов, около 100 минут).
     Длительное загрязнение за это время становится новой нормой. Для сброса
     эталона удалите файл состояния и заново откалибруйте датчик в чистом
     воздухе.
  3. Зависимость от профиля: изменение температуры или времени нагрева делает
     старые калибровочные данные недействительными. Не меняйте профиль после
     настройки.
  4. Датчик реагирует на падение сопротивления при любых летучих соединениях,
     но не определяет их химический состав.
  5. Температура в показаниях - это температура чипа BME680, а не комнаты.
     При работающем нагревателе она выше комнатной на пару градусов и зависит
     от профиля. Это не ошибка: и компенсация влажности, и температурная
     поправка (t_slope) работают с температурой чипа.

Итог: это инструмент для отслеживания динамики ("стал чище/грязнее"),
а не лабораторный анализатор. Для настоящего Bosch AQI нужен BSEC2
с C-оберткой.
"""
import os
import math
import json
from micropython import const
from air_quality import utils
from sensor_pack_2.ring_buffer import MeanRingBuffer
from sensor_pack_2.crc_mod import crc8


class AQIResult:
    """Результат расчета AQI.

    Кратко:
      - объект переиспользуемый: один экземпляр принадлежит трекеру и
        обновляется при каждом успешном update();
      - ссылку на результат нельзя хранить между вызовами update(), так как
        следующий вызов перезапишет поля.

    Поля: air_quality, accuracy, comp_gas, gas_baseline, absolute_humidity.
    """
    __slots__ = ("air_quality", "accuracy", "comp_gas", "gas_baseline", "absolute_humidity")

    def __init__(self):
        self.air_quality = 0.0
        self.accuracy = 0
        self.comp_gas = 0.0
        self.gas_baseline = 0.0
        self.absolute_humidity = 0.0

# Постоянные
# Версия формата файла состояния трекера
_AQI_STATE_VERSION = const(5)
# CRC-8 файла состояния: полином 0x31, начальное значение 0xFF (см. crc_mod.py)
_STATE_CRC_POLY = const(0x31)
_STATE_CRC_INIT = const(0xFF)
_MIN_BURN_IN_CYCLES = const(10)
# кол-во последних отсчётов прогрева (статистика по числу выборок, а не по времени)
_BURN_IN_TAIL = const(60)
_MAX_CALIBRATION_SIZE = const(100)
_MIN_GAS_RESISTANCE = 1.0   # Ом
_MAX_GAS_RESISTANCE = 10E6  # Ом
# Верхняя граница comp_gas. Окно хранит float32 (array('f')), поэтому значения
# выше этого предела отвергаются, чтобы не получить inf внутри буфера.
_MAX_COMP_GAS = 1e30

# Статусы сохранения состояния (int вместо bool: True раньше смешивал
# "записано сейчас" и "уже актуально, записи не было").
SAVE_WRITTEN = const(1)    # состояние записано на диск сейчас
SAVE_UNCHANGED = const(0)  # состояние не менялось с последней успешной записи
                           # в этом сеансе; наличие файла на диске НЕ проверяется
SAVE_EMPTY = const(-1)     # сохранять нечего: нет ни одного принятого измерения
# SAVE_ERROR возвращает только обёртка save_state() в main.py: сам трекер его
# не выдаёт (save_to_file() возбуждает OSError, которое ловит обёртка).
# Объявлен здесь, чтобы все коды статусов жили в одном числовом пространстве.
SAVE_ERROR = const(-2)     # запись не удалась: исключение перехвачено обёрткой


def _float_close(a, b) -> bool:
    """Сравнение двух float с допуском.

    Нужно для сверки коэффициентов калибровки: в MicroPython math.isclose
    может отсутствовать, а точное сравнение float хрупко (JSON-сериализация).
    """
    if a == b:
        return True
    d = abs(a - b)
    return d <= 1e-12 or d <= 1e-9 * max(abs(a), abs(b))


class AirQualityIndex:
    """Относительный индекс качества воздуха на основе датчика газа BME680.

    Алгоритм:
      1. Компенсирует влияние влажности и температуры на сопротивление газа.
      2. Ведет скользящее среднее "чистого воздуха" (gas_baseline).
      3. Возвращает качество в процентах: 100 % = воздух чище эталона,
         0 % = сильное загрязнение.
    """

    def __init__(
        self,
        burn_in_cycles=300,
        gas_recal_period=60,
        ph_slope=0.03,
        t_slope=0.0,
        t_ref=25.0
    ):
        """Создает трекер и настраивает калибровку.

        Что такое калибровочное окно:
          - это кольцевой буфер MeanRingBuffer на _MAX_CALIBRATION_SIZE (100)
            ячеек;
          - в нем лежат НЕ сырые Омы, а comp_gas (сопротивление, уже
            компенсированное по влажности и температуре);
          - эталон (gas_baseline) = среднее арифметическое содержимого окна.

        Зачем окно нужно:
          - одиночный замер шумный; среднее по окну гасит шум и дает
            устойчивый эталон "чистого воздуха";
          - окно скользящее: новое значение вытесняет самое старое, поэтому
            эталон медленно ползет за реальными изменениями - и вверх, и вниз
            с одинаковой скоростью.

        Почему окно "скользит" по отсчетам, а не по измерениям:
          - в рабочем режиме значение добавляется в окно не каждый цикл,
            а раз в gas_recal_period измерений;
          - поэтому в окно попадает одно измерение из каждых gas_recal_period,
            а окно охватывает _MAX_CALIBRATION_SIZE * gas_recal_period
            измерений (около 100 минут при типовых настройках);
          - эталон - среднее за последние ~100 минут, а не за 100 секунд.

        :param burn_in_cycles: число принятых измерений (успешных update())
            в состоянии прогрева. Длительность задается в секундах константой
            BURN_IN_TIME_S в main.py и пересчитывается от фактического периода
            датчика; 300 - только значение по умолчанию.
        :param gas_recal_period: число принятых измерений в рабочем состоянии
            между добавлениями одного отсчета в калибровочное окно. Окно
            хранит _MAX_CALIBRATION_SIZE последних отсчетов, поэтому
            охватывает _MAX_CALIBRATION_SIZE * gas_recal_period измерений.
        :param ph_slope: наклон компенсации влажности d(ln R)/d(abs_hum),
            измеряется на конкретной плате (как t_slope). Влияет на все comp_gas
            в окне и в файле состояния: смена значения делает сохраненное окно
            неверным, и загрузчик состояния его отбросит. Зависит от профиля
            нагрева.
        :param t_slope: температурный коэффициент d(ln R)/dT, измеряется на
            конкретной плате. Ноль означает, что поправка выключена. Зависит
            от профиля нагрева.
        :param t_ref: опорная температура температурной поправки. Внутри одного
            сеанса в отношении сигнал/эталон сокращается, но окно в файле
            состояния записано со старым t_ref, поэтому t_ref сохраняется и
            сверяется при загрузке (как ph_slope/t_slope).
        """
        if burn_in_cycles < _MIN_BURN_IN_CYCLES:
            raise ValueError(f"burn_in_cycles must be >= {_MIN_BURN_IN_CYCLES}")
        if gas_recal_period < 1:
            raise ValueError("gas_recal_period must be >= 1")
        if not 0.0 <= ph_slope <= 0.5:
            raise ValueError("ph_slope out of range")
        if not -0.1 <= t_slope <= 0.1:
            raise ValueError("t_slope out of range")
        if not isinstance(t_ref, (int, float)):
            raise ValueError("t_ref out of range")
        if not math.isfinite(t_ref) or not -40.0 <= t_ref <= 85.0:
            raise ValueError("t_ref out of range")

        self._slope = ph_slope
        self._burn_in_total = burn_in_cycles
        self._burn_in_remaining = burn_in_cycles
        self._gas_recal_period = gas_recal_period
        self._gas_recal_step = 0
        self._cycle_count = 0
        self._saved_cycle_count = -1

        # буфер
        self._gas_cal_data = MeanRingBuffer(_MAX_CALIBRATION_SIZE)
        self._gas_baseline = 0.0
        # для температурной компенсации сопротивления слоя (температура чипа, см. пункт 5 докстринга модуля)
        self._t_slope = t_slope
        self._t_ref = t_ref
        # переиспользуемый объект результата (обновляется в update())
        self._result = AQIResult()

    def _need_save(self) -> bool:
        """Возвращает True, если файл состояния имеет смысл записывать."""
        return self._cycle_count != self._saved_cycle_count

    def get_cycle_count(self) -> int:
        """Число принятых измерений с момента создания трекера, включая прогрев."""
        return self._cycle_count

    def get_burn_in_cycles(self) -> int:
        """Осталось циклов прогрева датчика."""
        return self._burn_in_remaining

    def get_accuracy(self) -> int:
        """Статус точности (аналог BSEC accuracy 0..3).

        0 - стабилизация (прогрев не завершен);
        1 - низкая уверенность: меньше gas_recal_period рабочих циклов
            после прогрева;
        2 - средняя уверенность: от gas_recal_period до 10 * gas_recal_period;
        3 - высокая уверенность: 10 * gas_recal_period и более.
        """
        if self._burn_in_remaining > 0:
            return 0
        n = self._cycle_count - self._burn_in_total
        if n < self._gas_recal_period:
            return 1
        if n < 10 * self._gas_recal_period:
            return 2
        return 3

    def get_gas_recal_period(self) -> int:
        """Период пересчета калибровочного окна в циклах измерений."""
        return self._gas_recal_period

    def get_gas_recal_step(self) -> int:
        """Число измерений с последнего пересчета окна.

        Ноль означает, что пересчет состоялся в текущем измерении.
        """
        return self._gas_recal_step

    def is_stabilized(self) -> bool:
        """True, если прогрев (burn-in) завершен.

        Это ещё не максимальная уверенность: accuracy становится 3 только
        через 10 * gas_recal_period рабочих циклов после прогрева
        (см. get_accuracy()).
        """
        return self._burn_in_remaining <= 0

    def gas_baseline(self) -> float:
        """Текущий эталон сопротивления датчика газа (чистый воздух)."""
        return self._gas_baseline

    # --- Сохранение / восстановление состояния (JSON) ---

    def get_state(self) -> dict:
        """Возвращает состояние трекера в виде dict для сохранения в JSON.

        Поля делятся на две группы.

        Поля состояния (восстанавливаются при загрузке как есть):
          - burn_in_remaining - оставшиеся циклы прогрева;
          - burn_in_total     - полная длительность прогрева;
          - gas_baseline      - текущий эталон чистого воздуха;
          - gas_cal_data      - содержимое калибровочного окна (comp_gas);
          - gas_recal_step    - число измерений с последнего пересчета окна;
          - cycle_count       - общее число принятых измерений.

        Поля параметров калибровки (НЕ восстанавливаются, а сверяются при
        загрузке с текущими значениями конструктора):
          - version  - версия формата/семантики файла состояния;
          - ph_slope - коэффициент компенсации влажности;
          - t_slope  - температурный коэффициент компенсации;
          - t_ref    - опорная температура температурной поправки.

        Окно хранит comp_gas, посчитанные именно с этими коэффициентами,
        поэтому load_state сверяет их: расхождение означает, что файл устарел
        (ValueError -> "starting fresh").

        Примечание: t_ref тоже сохраняется и сверяется. Внутри одного сеанса
        множитель exp(-t_slope * t_ref) сокращается в отношении сигнал/эталон,
        но окно в файле записано со старым t_ref: при его смене между сеансами
        масштаб нового comp_gas и эталона разойдется, и без сверки t_ref это
        исказило бы AQI.

        См. также: load_state, save_to_file.
        :return: dict для json.dump().
        """

        return {
            "version": _AQI_STATE_VERSION,
            "burn_in_remaining": self._burn_in_remaining,
            "burn_in_total": self._burn_in_total,
            "gas_baseline": self._gas_baseline,
            "gas_cal_data": self._gas_cal_data.to_list(),
            "gas_recal_step": self._gas_recal_step,
            "cycle_count": self._cycle_count,
            "t_slope": self._t_slope,
            "ph_slope": self._slope,
            "t_ref": self._t_ref,
        }

    def load_state(self, state: dict):
        """Восстанавливает состояние трекера из dict.

        Соглашение: данные в файле имеют смысл только при тех параметрах
        калибровки, при которых они были посчитаны. Окно хранит значения
        comp_gas, скомпенсированные теми значениями ph_slope/t_slope/t_ref, что
        были при записи. Поэтому:
          - поля состояния (burn_in_total, burn_in_remaining, baseline, окно,
            счетчики) восстанавливаются из файла;
          - поля параметров (version, ph_slope, t_slope, t_ref)
            НЕ восстанавливаются, а сверяются с текущими значениями
            конструктора.

        Расхождение параметров означает, что файл устарел: возбуждается
        ValueError, и load_from_file начинает калибровку заново.

        :raises ValueError: данные неверны или параметры калибровки не совпадают
            с сохраненными в файле.
        """

        if not isinstance(state, dict):
            raise ValueError("state must be a dict")

        # --- проверка на правильность ---
        version = state.get("version", 0)
        if not isinstance(version, int) or version != _AQI_STATE_VERSION:
            raise ValueError("Unsupported state version: %r" % (version,))

        burn_in = state.get("burn_in_remaining")
        if not isinstance(burn_in, int) or burn_in < 0:
            raise ValueError("Invalid burn_in_remaining: %r" % (burn_in,))

        # burn_in_total - факт о состоявшемся (или идущем) прогреве, а не
        # параметр калибровки: восстанавливаю его из файла, а не сверяю.
        burn_in_total = state.get("burn_in_total")
        if not isinstance(burn_in_total, int) or burn_in_total < _MIN_BURN_IN_CYCLES:
            raise ValueError("Invalid burn_in_total: %r" % (burn_in_total,))
        if burn_in > burn_in_total:
            raise ValueError("burn_in_remaining exceeds burn_in_total")

        # Окно записано именно с этими значениями коэффициентов!
        # Сверяю с допуском: точное сравнение float хрупко (JSON-сериализация).
        for name, actual in (("t_slope", self._t_slope),
                             ("ph_slope", self._slope),
                             ("t_ref", self._t_ref)):
            saved = state.get(name)
            if not isinstance(saved, (int, float)) or not _float_close(saved, actual):
                raise ValueError(f"{name} differs from saved state: {saved!r} != {actual!r}")

        baseline = state.get("gas_baseline")
        if not isinstance(baseline, (int, float)) or not math.isfinite(baseline) or baseline < 0:
            raise ValueError("Invalid gas_baseline: %r" % (baseline,))
        # baseline == 0 допустим только для незавершённого прогрева (чекпойнт).
        if burn_in == 0 and baseline <= 0:
            raise ValueError("gas_baseline must be positive when burn-in is finished")
        # При незавершённом прогреве эталон ещё не сформирован: он ровно 0.
        if burn_in > 0 and baseline > 0:
            raise ValueError("gas_baseline must be 0 while burn-in is in progress")

        cal_data = state.get("gas_cal_data", [])
        if not isinstance(cal_data, list):
            raise ValueError("gas_cal_data must be a list")
        if len(cal_data) > _MAX_CALIBRATION_SIZE:
            raise ValueError("gas_cal_data too long: %d (max %d)" % (len(cal_data), _MAX_CALIBRATION_SIZE))
        for i, val in enumerate(cal_data):
            if not isinstance(val, (int, float)) or not math.isfinite(val) or val <= 0:
                raise ValueError("Invalid gas_cal_data[%d]: %r" % (i, val))

        if burn_in == 0 and not cal_data:
            raise ValueError("gas_cal_data is empty while burn-in is finished")
        recal_step = state.get("gas_recal_step", 0)
        if not isinstance(recal_step, int) or recal_step < 0:
            raise ValueError("Invalid gas_recal_step: %r" % (recal_step,))

        cycle_count = state.get("cycle_count", 0)
        if not isinstance(cycle_count, int) or cycle_count < 0:
            raise ValueError("Invalid cycle_count: %r" % (cycle_count,))

        # cycle_count не может быть меньше числа уже пройденных циклов прогрева,
        # иначе get_accuracy() получит отрицательный n.
        burn_in_done = burn_in_total - burn_in
        if cycle_count < burn_in_done:
            raise ValueError("cycle_count is inconsistent with burn-in progress")

        # --- всё в порядке, присваиваю ---
        self._burn_in_total = burn_in_total
        self._burn_in_remaining = burn_in
        self._gas_baseline = float(baseline)
        self._gas_cal_data.clear()
        for val in cal_data:
            self._gas_cal_data.push(val)
        self._gas_recal_step = recal_step
        self._cycle_count = cycle_count
        self._saved_cycle_count = cycle_count

    def save_to_file(self, filename: str) -> int:
        """Сохраняет состояние трекера в JSON-файл.

        Вызов дорогой: запись во flash (износ ячеек) плюс выделение ОЗУ под
        список из _MAX_CALIBRATION_SIZE значений внутри get_state(). Не
        вызывайте его после каждого update(): значимые данные меняются только
        раз в gas_recal_period успешных измерений.

        Терминология:
          - цикл - один вызов update(), прошедший проверку входных данных
            и увеличивший _cycle_count на единицу;
          - в этих же единицах заданы burn_in_cycles и gas_recal_period.

        Когда вызывать:
          - сразу после завершения прогрева (get_burn_in_cycles() стал 0) -
            обязательно;
          - периодически во время прогрева: это чекпойнт, чтобы потеря питания
            не откатывала прогресс к нулю (разумно раз в несколько сотен циклов);
          - периодически во время работы: значимые данные (gas_cal_data,
            gas_baseline) меняются раз в gas_recal_period циклов. Разумный
            интервал - 10 обновлений окна (10 * gas_recal_period измерений);
          - перед machine.deepsleep() или выключением питания: блок finally при
            deepsleep не выполняется, состояние нужно сохранить заранее.

        Оговорка про finally: вызывающий может ограничить запись только
        подтверждёнными снимками (см. main.py: после прогрева save_state
        вызывается лишь когда открыты все гейты/условные ворота снимка). Тогда при штатном
        завершении работы состояние намеренно НЕ сохраняется: непроверенное
        окно не должно(!) перезаписывать проверенный эталон, и добавлять вызов в
        finally не нужно.

        Если не вызывать save_to_file, теряется прогресс: счетчики cycle_count
        и gas_recal_step, содержимое окна и, если не сохранён завершённый
        прогрев, весь прогресс целиком.

        Формат файла: первая строка "crc8=0xNN" с CRC-8, затем JSON-строка
        состояния. CRC считается по байтам JSON-строки.

        :param filename: путь к файлу (например, "aqi_state.json").
        :return: код статуса: SAVE_WRITTEN - состояние записано на диск сейчас;
            SAVE_UNCHANGED - состояние не менялось с последней успешной записи
            в этом сеансе, запись не выполнялась (наличие файла на диске не
            проверяется); SAVE_EMPTY - сохранять нечего (ещё не было ни одного
            принятого измерения, cycle_count == 0).
        :raises OSError: если записать файл не удалось.
        """

        if self._cycle_count == 0:
            return SAVE_EMPTY  # ещё ни одного принятого измерения
        if not self._need_save():
            return SAVE_UNCHANGED  # ничего не изменилось
        state = self.get_state()
        # Сериализую состояние в строку и считаю CRC-8 по ее байтам.
        payload = json.dumps(state)
        crc = crc8(payload.encode(), _STATE_CRC_POLY, _STATE_CRC_INIT)
        text = "crc8=0x%02X\n%s" % (crc, payload)
        # Сначала пишу во временный файл, затем заменяю целевой.
        tmp_filename = filename + ".tmp"
        with open(tmp_filename, "w") as f:
            f.write(text)
        try:
            # На портах, где rename поверх целевого файла поддерживается
            # (POSIX/LittleFS), замена атомарна. Где нет - см. fallback ниже:
            # там есть короткое окно без целевого файла (плата за совместимость).
            os.rename(tmp_filename, filename)
        except OSError:
            # rename поверх не поддерживается (например, целевой файл существует
            # и не перезаписывается): удаляю старый файл и повторяю rename.
            try:
                os.remove(filename)
            except OSError:
                pass
            try:
                os.rename(tmp_filename, filename)
            except OSError:
                # rename не поддерживается вообще - пишу напрямую в целевой файл
                with open(filename, "w") as f:
                    f.write(text)
                # Удаляю tmp, если остался
                try:
                    os.remove(tmp_filename)
                except OSError:
                    pass
        #
        self._saved_cycle_count = self._cycle_count
        return SAVE_WRITTEN

    def load_from_file(self, filename):
        """Загружает состояние трекера из файла с проверкой CRC-8.

        Формат файла: первая строка "crc8=0xNN", далее JSON-строка состояния.
        CRC-8 считается по байтам JSON-строки. При несовпадении (порча файла,
        ручная правка) состояние отвергается и калибровка начинается заново.

        :param filename: путь к файлу.
        :return: True, если состояние успешно загружено и CRC совпал; False,
            если файл отсутствует, поврежден, не прошел проверку CRC или
            параметров.
        """
        try:
            with open(filename, "r") as f:
                raw = f.read()
        except OSError:
            # Файл не существует - начинаю с исходного состояния
            return False
        except Exception as ex:
            # Непонятная ошибка
            print(f"Warning: Failed to load AQI state: {ex}")
            return False

        # --- проверка CRC-8 ---
        head, sep, payload = raw.partition("\n")
        if not sep:
            print(f"Warning: AQI state file {filename} has no CRC header (legacy format?), starting fresh")
            return False
        if not head.startswith("crc8="):
            print(f"Warning: AQI state file {filename} has invalid CRC header, starting fresh")
            return False
        try:
            saved_crc = int(head[5:], 16)
        except ValueError:
            print(f"Warning: AQI state file {filename} has invalid CRC header, starting fresh")
            return False
        if not 0 <= saved_crc <= 0xFF:
            print(f"Warning: AQI state file {filename} has invalid CRC value, starting fresh")
            return False
        if crc8(payload.encode(), _STATE_CRC_POLY, _STATE_CRC_INIT) != saved_crc:
            print(f"Warning: AQI state file {filename} CRC mismatch, starting fresh")
            return False

        # --- разбор JSON ---
        try:
            state = json.loads(payload)
        except ValueError:
            # Файл повреждён (неверный JSON)
            print(f"Warning: AQI state file {filename} is corrupted, starting fresh")
            return False
        except Exception as ex:
            # Непонятная ошибка
            print(f"Warning: Failed to load AQI state: {ex}")
            return False

        try:
            self.load_state(state)
            return True
        except ValueError as ex:
            print(f"Warning: Invalid AQI state data: {ex}, starting fresh")
            return False

    # --- Внутренние методы ---

    def _push_cal(self, value):
        """Добавляет значение в калибровочное окно с ограничением размера."""
        self._gas_cal_data.push(value)

    @staticmethod
    def _is_valid_gas(gas_resistance: float) -> bool:
        """Проверяет корректность сопротивления датчика газа."""
        return (
            gas_resistance is not None
            and math.isfinite(gas_resistance)
            and _MIN_GAS_RESISTANCE <= gas_resistance <= _MAX_GAS_RESISTANCE
        )

    # --- Основной API ---

    def update(self, temperature: float, relative_humidity: float, gas_resistance: float) -> AQIResult | None:
        """Обновляет трекер новыми данными и возвращает AQIResult или None.

        :return: AQIResult (переиспользуемый объект трекера) или None, если
            данные неверны либо прогрев (burn-in) не завершен. Не храните
            ссылку на результат между вызовами update().
        """
        # Проверка входных данных
        # -40 .. +85 - диапазон работы датчика
        if not (math.isfinite(temperature) and -40.0 <= temperature <= 85.0):
            return None
        # предельные значения относительной влажности
        if not (math.isfinite(relative_humidity) and 0.0 <= relative_humidity <= 100.0):
            return None
        if not AirQualityIndex._is_valid_gas(gas_resistance):
            return None

        # Расчёт абсолютной влажности и компенсация газа.
        # Использую публичные функции utils без проверки входа: вход уже проверен выше,
        # повторная проверка была бы лишней работой и могла бы бросить ValueError наружу.
        rho_max = utils.water_sat_density_unchecked(temperature)
        abs_humidity = utils.absolute_humidity_unchecked(relative_humidity, rho_max)
        comp_gas = utils.compensate_gas_res_unchecked(gas_resistance, self._slope, abs_humidity)
        # Температурная поправка: k = d(ln(R))/dT, измеряется на плате.
        comp_gas *= math.exp(self._t_slope * (temperature - self._t_ref))

        # Верхняя граница: окно хранит float32, слишком большое comp_gas
        # превратилось бы в inf уже внутри буфера и испортило бы сумму.
        if not math.isfinite(comp_gas) or comp_gas <= 0 or comp_gas > _MAX_COMP_GAS:
            return None

        self._cycle_count += 1

        # --- Состояние стабилизации (burn-in) ---
        if self._burn_in_remaining > 0:
            self._burn_in_remaining -= 1
            # 'голова' прогрева (remaining >= _BURN_IN_TAIL): только ждём выхода
            # чувствительного слоя на плато, данные не собираем.
            # 'хвост' прогрева (remaining < _BURN_IN_TAIL): набираю окно последних
            # _BURN_IN_TAIL отсчётов и усредняю - эталон = среднее хвоста.
            if self._burn_in_remaining < _BURN_IN_TAIL:
                if self._burn_in_remaining == _BURN_IN_TAIL - 1:
                    self._gas_cal_data.clear()
                self._push_cal(comp_gas)
                if self._burn_in_remaining == 0:
                    self._gas_baseline = self._gas_cal_data.mean()
            return None

        # Периодическая перекалибровка (борьба с дрейфом датчика)
        self._gas_recal_step += 1
        if self._gas_recal_step >= self._gas_recal_period:
            self._gas_recal_step = 0
            self._push_cal(comp_gas)
            self._gas_baseline = self._gas_cal_data.mean()

        # --- Расчёт индекса качества воздуха ---
        if self._gas_baseline <= 0:
            return None

        ratio = comp_gas / self._gas_baseline
        air_quality = 100.0 * min(ratio * ratio, 1.0)
        # Заполняю переиспользуемый результат (см. AQIResult).
        # Порядок полей: air_quality, accuracy, comp_gas, gas_baseline, absolute_humidity.
        res = self._result
        res.air_quality = air_quality
        res.accuracy = self.get_accuracy()
        res.comp_gas = comp_gas
        res.gas_baseline = self._gas_baseline
        res.absolute_humidity = abs_humidity
        return res

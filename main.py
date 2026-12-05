# MIT license
# Copyright (c) 2022-2026 Roman Shevchik
import math
import time
from micropython import const
from machine import I2C, SoftI2C, Pin
from air_quality.tracker import (AirQualityIndex, AQIResult,
                                 SAVE_WRITTEN, SAVE_UNCHANGED, SAVE_EMPTY,
                                 SAVE_ERROR)
from sensor_pack_2.bus_service import I2cAdapter
from bme680mod import BME680

REPEAT_COUNT = const(400)
# Первый цикл для измерения температуры, давления и влажности воздуха (нагреватель выключен)!
TPH_ONLY_COUNT = const(100)
# Путь к файлу состояния трекера
AQI_STATE_FILE = "aqi_state.json"
# считаю воздух чистым, когда его 'качество' выше этого порога
CLEAN_AQI_THRESHOLD = const(95) # [%]
# comp_gas не должен превышать baseline более чем на 5%
BASELINE_GAP_EPS = 0.05
# Выход из главного цикла после стольких чистых снимков
MAX_CLEAN_SAVES = const(3)
MAX_SAVE_FAILS = const(3)
# Период контрольной точки прогрева (в циклах): раз в столько принятых измерений
# состояние сохраняется, чтобы потеря питания не откатывала прогрев к нулю.
BURN_IN_SAVE_PERIOD = const(500)
# Стабильность эталона
# Порог в долях. baseline считается устоявшимся, если между пересчётами
# калибровочного окна (окно GAS_RECAL_TIME_S секунд) смещается менее чем на 1 %.
BASELINE_STABLE_EPS = 0.01
# 5 стабильных окон подряд
MIN_STABLE_WINDOWS = const(5)
# Порог плоскости сигнала. Cмещение comp_gas за последние FLAT_WINDOW циклов (окно плоскости) не должно превышать 1 %.
FLATNESS_EPS = 0.01
# Окно пересчёта baseline в трекере
GAS_RECAL_TIME_S = const(60)


# для расчетов времени
MS_PER_SECOND = const(1000)
SECONDS_PER_MINUTE = const(60)
# MS_PER_MINUTE = const(MS_PER_SECOND * SECONDS_PER_MINUTE)

# --- Время задаётся в секундах, числа циклов ВЫЧИСЛЯЮТСЯ ---
SLEEP_MARGIN_MS = const(50)     # запас 'сна' поверх измерения
IO_MARGIN_MS = const(10)        # чтение данных, печать, накладные расходы цикла

BURN_IN_TIME_S = const(11 * 60)       # прогрев чувствительного слоя до плато
CLEAN_SERIES_TIME_S = const(10 * 60)  # серия чистых замеров для снимка
FLAT_WINDOW_TIME_S = const(72)        # окно плоскости и кольца gap
SESSION_TIME_S = const(70 * 60)       # burn-in + разгон точности + 3 серии
GAS_GUARD_TIME_S = const(23)          # терпение к серии неверных газовых отсчётов


class BaselineStability:
    """Следит за устоявшимся эталоном (gas_baseline).

    Признак готовности это не максимум значения, а равнина(плоская горизонт. часть графика) на высоком уровне. Общий дрейф baseline за серию
    пересчётов калибровочного окна меньше порога.
    """

    def __init__(self, eps: float, min_windows: int, initial: float = 0.0):
        self._eps = eps
        self._min_windows = min_windows
        # baseline прошлого пересчёта окна
        self._last = initial
        # суммарный дрейф за текущую серию стабильных окон
        self._drift = 0.0
        # счётчик стабильных пересчётов подряд
        self._windows = 0

    def update(self, baseline: float) -> None:
        if self._last > 0:
            # дрейф в долях, нормирую
            self._drift += abs(baseline - self._last) / self._last
            if self._drift < self._eps:
                self._windows += 1
            else:
                self._windows = 0
                self._drift = 0.0
        self._last = baseline


    def is_ready(self) -> bool:
        """Возвращает Истина, когда эталон набрал достаточно стабильных окон."""
        return self._windows >= self._min_windows

    def get_value(self) -> float:
        """Возвращает текущий baseline (для диагностики)."""
        return self._last

    def reset(self) -> None:
        """Сбрасывает накопленную серию стабильных окон.

        Вызывается после снимка эталона. Счётчик стабильных окон обнуляется,
        чтобы каждый следующий снимок заново набирал серию стабильных окон,
        а не опирался на стабильность, подтверждённую для прошлого снимка.
        Последний baseline (_last) сохраняется: дрейф следующей серии
        считается от него.
        """
        self._drift = 0.0
        self._windows = 0


class CleanAirStreak:
    """Счётчик чистых замеров подряд - сторож снимка эталона.

    Термины: "чистый замер", "снимок эталона", "эталон чистоты (baseline)",
    "gap", "плоскость" - определены в справочнике терминов (glossary.md),
    разделы "Калибровка и эталон" и "Условия снимка эталона".

    Класс накапливает серию чистых замеров. Замер, не прошедший хотя бы одно из
    двух условий чистого замера (accuracy = 3 и качество воздуха не ниже
    порога), разрывает серию: счётчик и вся накопленная статистика
    сбрасываются (reset()). Класс даёт три из четырёх условий снимка,
    но решение принимает экземпляр SnapshotGate:

      1. Длина серии (is_ready) - отсекает случайный выброс: одиночный
         чистый замер среди загрязнённого воздуха не перепишет файл.
      2. Плоскость (is_flat) - отсекает затухающий хвост: сигнал после
         проветривания ползёт к плато, а не прыгает на него. Если за серию
         comp_gas сместился больше чем на eps, сигнал ещё на склоне -
         снимать нельзя.
      3. Согласование (gap_mean) - проверяет, что сигнал и эталон сейчас
         почти совпадают: записывать эталон при расхождении в 20% бессмысленно.

    Как gap_mean() измеряет "сейчас", а не "с начала серии"?
    --------------------------------------------------------
    Кольцо _gaps хранит gap только последних window замеров серии,
    свежие значения вытесняют старые. Поэтому среднее берётся по недавней
    истории: ранняя фаза восстановления сигнала (gap до 25%) больше не
    запирает проверку согласования навсегда. Вне серии кольцо пусто,
    gap_mean() возвращает 1E9 - проверка не проходит.

    Как is_flat() измеряет "сейчас", а не "с начала серии"?
    --------------------------------------------------------
    is_flat() сравнивает средние половин кольца comp_gas за последние
    window замеров серии: старая половина против новой. Поэтому плоскость -
    свойство недавней истории, а не всей серии с её начала: сигнал,
    поднявшийся на 24% за сессию, не запирает проверку навсегда. Пока кольцо
    не заполнено (меньше window замеров подряд), is_flat() возвращает Ложь.


    Неверный газ: если датчик выдал мусор, main.py НЕ вызывает update() -
    серия приостанавливается, а не сбрасывается. Зависание железа - это не
    загрязнение воздуха.

    :param min_streak: нужная длина серии чистых замеров, в циклах
        (см. справочник, "цикл"). Число циклов. Вычисляется в main.py из CLEAN_SERIES_TIME_S и фактического периода измерения датчика.
    :param threshold: порог качества воздуха в процентах (0..100),
        ниже которого замер не считается чистым.
    :param window: длина колец (gap и comp_gas), в циклах. Определяет, за
        какой недавний отрезок gap_mean() и is_flat() усредняют историю.
        Должно быть чётным (кольцо делится пополам)!
    """

    def __init__(self, min_streak: int, threshold: int, window: int):
        if window % 2 != 0:
            raise ValueError("FLAT_WINDOW must be even!")
        self._min_streak = min_streak
        self._threshold = threshold
        self._n = 0
        self._window = window
        # окно обязано быть чётным!
        self._half = window // 2
        # Кольцо gap последних window замеров серии
        self._gaps = [0.0] * window
        self._gi = 0
        self._gcount = 0
        self._gap_sum = 0.0
        # Кольцо comp_gas последних window замеров серии и суммы половин
        self._comps = [0.0] * window
        self._ci = 0
        self._ccount = 0
        self._sum_old = 0.0
        self._sum_new = 0.0
        self._sums_ready = False

    def update(self, accuracy, air_quality, gap_val: float, comp_gas: float) -> None:
        if accuracy >= 3 and air_quality >= self._threshold:
            self._n += 1
            # кольцо gap
            if self._gcount == self._window:
                self._gap_sum -= self._gaps[self._gi]
            else:
                self._gcount += 1
            self._gaps[self._gi] = gap_val
            self._gap_sum += gap_val
            self._gi = (self._gi + 1) % self._window
            # кольцо comp для плоскости
            if self._ccount < self._window:
                self._comps[self._ci] = comp_gas
                self._ci = (self._ci + 1) % self._window
                self._ccount += 1
                if self._ccount == self._window:
                    # кольцо заполнилось: суммы половин считаю один раз
                    self._sum_old = 0.0
                    self._sum_new = 0.0
                    for k in range(self._window):
                        v = self._comps[(self._ci + k) % self._window]
                        if k < self._half:
                            self._sum_old += v
                        else:
                            self._sum_new += v
                    self._sums_ready = True
            else:
                # новое значение замещает старейший элемент кольца;
                # старейший элемент младшей половины переходит в старшую
                idx_out = self._ci
                idx_move = (self._ci + self._half) % self._window
                moved = self._comps[idx_move]
                self._sum_old += moved - self._comps[idx_out]
                self._sum_new += comp_gas - moved
                self._comps[idx_out] = comp_gas
                self._ci = (self._ci + 1) % self._window
        else:
            self.reset()

    def is_flat(self, eps: float) -> bool:
        """Истина, когда среднее comp_gas за более старую половину кольца и за более новую,
        различаются меньше чем на eps (в долях)."""
        if not self._sums_ready:
            return False
        return abs(self._sum_new - self._sum_old) / self._sum_old < eps

    def gap_mean(self) -> float:
        return self._gap_sum / self._gcount if self._gcount else 1E9

    def is_ready(self) -> bool:
        return self._n >= self._min_streak

    def get_n(self) -> int:
        """Возвращает текущую длину серии чистых замеров."""
        return self._n

    def reset(self) -> None:
        self._n = 0
        self._gi = 0
        self._gcount = 0
        self._gap_sum = 0.0
        self._ci = 0
        self._ccount = 0
        self._sum_old = 0.0
        self._sum_new = 0.0
        self._sums_ready = False



class InvalidGasGuard:
    """Страховка от зависшего датчика: считает неверные газовые отсчёты
    подряд и требует прервать цикл, если их слишком много."""

    def __init__(self, max_streak: int):
        self._max_streak = max_streak
        self._n = 0

    def update(self, is_valid: bool) -> bool:
        """Обновляет счётчик и возвращает Истина, если цикл можно продолжать."""
        self._n = 0 if is_valid else self._n + 1
        return self._n < self._max_streak


def save_state(_tracker: AirQualityIndex, reason_val: str = "unknown") -> int:
    """Сохраняет состояние трекера в AQI_STATE_FILE и выводит результат в консоль.

    Использует глобальный AQI_STATE_FILE; трекер передаётся параметром.
    Исключения глушатся намеренно: сбой записи во flash не должен прерывать
    цикл измерений, поэтому функцию безопасно вызывать и из finally (наружу
    исключение не уйдёт).

    Возвращает код статуса (int), а не bool: так вызывающий код отличает
    реальную запись (SAVE_WRITTEN) от "уже актуально" (SAVE_UNCHANGED).

    Моменты вызова: контрольная точка прогрева, завершение прогрева, снимок
    чистого воздуха, а также перед machine.deepsleep() - блок finally при
    deepsleep не выполняется, состояние нужно сохранить заранее.

    ВАЖНО: main.py намеренно НЕ вызывает save_state() в finally при штатном
    завершении. После прогрева состояние записывается только по снимку эталона
    (когда открыты все гейты): непроверенное окно не должно перезаписывать
    проверенный эталон. Отсутствие вызова в finally - это политика, а не
    забывчивость.

    :param _tracker: экземпляр AirQualityIndex.
    :param reason_val: короткая метка причины для журнала, например
        "burn-in checkpoint", "burn-in complete", "clean air snapshot".
    :return: SAVE_WRITTEN - записано сейчас; SAVE_UNCHANGED - состояние не
        менялось с последней успешной записи в этом сеансе, записи не было
        (наличие файла на диске не проверяется); SAVE_EMPTY - сохранять нечего
        (нет принятых измерений); SAVE_ERROR - запись не удалась (исключение
        перехвачено).
    """
    try:
        status = _tracker.save_to_file(AQI_STATE_FILE)
        if status == SAVE_WRITTEN:
            print(f"AQI state saved: {AQI_STATE_FILE} ({reason_val})")
        elif status == SAVE_UNCHANGED:
            print(f"AQI state unchanged since last save: {AQI_STATE_FILE} ({reason_val})")
        elif status == SAVE_EMPTY:
            print("AQI state not saved: no data yet")
        return status
    except Exception as ex:
        print(f"Warning: failed to save AQI state: {ex}")
        return SAVE_ERROR


class SnapshotGate:
    """Политика снимков эталона: условия снимка плюс счётчики.

    Владеет двумя сторожами (CleanAirStreak, BaselineStability) и всеми
    счётчиками политики снимков. Проверяет четыре условия и решает, разрешён
    ли снимок, сколько снимков уже сделано и сколько записей подряд
    провалилось. Сама запись во flash - снаружи: политика отделена от I/O.

    Снимок готов к сохранению, когда одновременно выполнены четыре условия:
      1. длина последовательности чистых измерений (is_ready);
      2. устоявшийся эталон между пересчётами окна (stability);
      3. плоскость сигнала в последнем окне (is_flat);
      4. сигнал и эталон согласованы (gap_mean).
    """

    def __init__(self, air_clean: CleanAirStreak, stab: BaselineStability,
                 flatness_eps: float, gap_eps: float,
                 max_clean_saves: int, max_save_fails: int):
        self._clean = air_clean
        self._stability = stab
        self._flatness_eps = flatness_eps
        self._gap_eps = gap_eps
        self._max_clean_saves = max_clean_saves
        self._max_save_fails = max_save_fails
        # подтверждённых снимков сделано
        self._clean_saves = 0
        # записей подряд закончились неудачей
        self._save_fails = 0

    def update(self, value: AQIResult, recalculated: bool) -> None:
        """Обновление.

        :param value: AQIResult от tracker.update(), не None.
        :param recalculated: True, если трекер в этом замере пересчитал окно
            (tracker.get_gas_recal_step() == 0). Между пересчётами эталон
            не меняется, кормить stability чаще бессмысленно.
        """
        if recalculated:
            self._stability.update(value.gas_baseline)
        _gap = abs(value.comp_gas - value.gas_baseline) / value.gas_baseline
        self._clean.update(value.accuracy, value.air_quality, _gap, value.comp_gas)

    def is_ready(self) -> bool:
        """Истина, когда эталон можно записать. Дешёвые проверки первыми."""
        return (self._clean.is_ready()
                and self._stability.is_ready()
                and self._clean.is_flat(self._flatness_eps)
                and self._clean.gap_mean() < self._gap_eps)

    def is_done(self) -> bool:
        """Истина, когда сделаны все запланированные чистые снимки."""
        return self._clean_saves >= self._max_clean_saves

    def get_clean_saves(self) -> int:
        """Число уже сделанных чистых снимков (для журнала)."""
        return self._clean_saves

    def note_saved(self) -> None:
        """Успешная запись снимка.

        Сбрасывает серию чистых замеров и стабильность эталона, увеличивает
        счётчик снимков и обнуляет счётчик подряд-сбоев. Каждый следующий
        снимок заново набирает и серию чистых замеров, и серию стабильных
        окон: стабильность, подтверждённая для прошлого эталона, к текущему
        не относится!
        """
        self._clean.reset()
        self._stability.reset()
        self._clean_saves += 1
        self._save_fails = 0

    def note_save_failed(self) -> bool:
        """Регистрирует неудачную запись снимка.

        :return: True, если исчерпан лимит подряд-сбоев (пора остановиться).
        """
        self._save_fails += 1
        return self._save_fails >= self._max_save_fails



if __name__ == '__main__':
    # Инициализация I2C (id=1 для Arduino Nano RP2040 Connect)
    # Если используете другой порт или плату, измените id и/или добавьте scl/sda
    sda_pin = 8  # Replace with your SDA pin
    scl_pin = 9  # Replace with your SCL pin
    # ESP32-C3 не имеет аппаратного I2C. Там, где он есть, используйте I2C(!) вместо SoftI2C!
    bus = SoftI2C(sda=Pin(sda_pin), scl=Pin(scl_pin), freq=400_000)
    # bus = I2C(id=1, freq=400_000)
    adaptor = I2cAdapter(bus)

    # Инициализация датчика
    bme = BME680(adaptor)
    chip_id = bme.get_id()
    print(f"Chip ID: {chip_id.chip_id:#x}")

    bgas = True
    default_gas_id = 0

    # настройка профиля нагревателя
    bme.heater_set_point(
        gas_id=default_gas_id,
        current=5,
        wait_time=40,
        hot_plate_temperature=300
    )

    # Передискретизация.
    # Никогда(!) не пропускай измерение температуры (osrs_temp=0), она нужна для компенсации!
    bme.set_oversamplings(osrs_temp=2, osrs_hum=1, osrs_press=1)
    bme.set_iir_filter(2)

    # Измерение только давления, температуры и влажности.
    # Нагреватель выключен полностью: run_gas=0 и heat_off=1 (меняется только кэш, физическая запись обоих битов произойдёт при первом вызове start_measurement()).
    bme.heater_disable()  # сброс бита run_gas (0x71<4>) и установка бита heat_off (0x70<3>)

    print("\n--- Цикл 1: T/P/H, нагреватель выключен ---")
    for i in range(TPH_ONLY_COUNT):
        # Запуск измерения (физическая запись ctrl_gas_0/1 + ctrl_meas с Forced)
        bme.start_measurement()

        # Ожидание завершения измерения (в мс + запас 50 мс)
        # get_measure_duration возвращает микросекунды
        wait_time_ms = SLEEP_MARGIN_MS + bme.get_measure_duration(include_wait_time=True) // 1000
        time.sleep_ms(wait_time_ms)

        # Чтение данных (температуру всегда читаю первой!)
        t = bme.get_temperature()
        h = bme.get_humidity()
        pas = bme.get_pressure()

        print(f"[{i + 1}] T={t:.2f} гр. Ц.; H={h:.2f} %; P={pas:.2f} Pa;")

    # Тот, кого не интересует качество воздуха(MOx датчик) может остановиться сдесь и ограничится циклом for i in range(TPH_ONLY_COUNT):
    
    # Конец первого цикла. Теперь настраиваю нагреватель и включаем измерение сопротивления датчика газа.
    # heater_enable() устанавливает бит run_gas=1 и сбрасывает бит heat_off=0 (только кэш!).
    # Профиль res_heat/gas_wait/idac уже установлен методом heater_set_point() выше.
    bme.heater_enable()
    #
    if bgas:
        # Включение измерения газа для выбранного профиля (параметр gas_id)
        bme.heater_enable_set_point(gas_id=default_gas_id, run_gas_conversion=True)

    # --- Фактический период цикла: от датчика ---
    # get_measure_duration возвращает длительность полного измерения в микросекундах,
    # уже с временем работы нагревателя. Добавляю запас на сон и накладные расходы.
    measure_ms = bme.get_measure_duration(include_wait_time=True) // 1000
    period_ms = measure_ms + SLEEP_MARGIN_MS + IO_MARGIN_MS
    cycles_per_second = MS_PER_SECOND / period_ms

    burn_in_cycles = round(BURN_IN_TIME_S * cycles_per_second)
    MIN_CLEAN_SERIES = round(CLEAN_SERIES_TIME_S * cycles_per_second)
    FLAT_WINDOW = round(FLAT_WINDOW_TIME_S * cycles_per_second)
    recal_window_cycles = round(GAS_RECAL_TIME_S * cycles_per_second)
    if FLAT_WINDOW % 2:  # кольцо плоскости обязано делиться пополам
        FLAT_WINDOW += 1
    MAX_MAIN_CYCLES = round(SESSION_TIME_S * cycles_per_second)
    print(f"Cycle period: {period_ms:.0f} ms (~{cycles_per_second:.1f} Hz) -> "
          f"burn-in {burn_in_cycles}, series {MIN_CLEAN_SERIES}, "
          f"window {FLAT_WINDOW}, recal {recal_window_cycles}, "
          f"budget {MAX_MAIN_CYCLES} cycles")

    # Инициализация трекера качества воздуха
    tracker = AirQualityIndex(burn_in_cycles=burn_in_cycles, gas_recal_period=recal_window_cycles)
    # Загрузка сохраненного состояния с проверкой результата
    if tracker.load_from_file(AQI_STATE_FILE):
        print(f"AQI state loaded from {AQI_STATE_FILE} "
              f"(accuracy: {tracker.get_accuracy()}/3, "
              f"burn-in remaining: {tracker.get_burn_in_cycles()})")
    else:
        print("Starting AQI tracker from scratch (no valid state file found)")


    print("\n--- Без использования итератора (прямые вызовы) ---")

    # Этот блок греет датчик и не заполняет данными трекер!
    # Здесь чувствительный слой газового датчика проходит первую, после начала работы программы, стабилизацию
    # после включения питания: его сопротивление дрейфует и выходит на установившийся
    # уровень. Если запускать burn-in трекера на этих данных, эталон чистого воздуха
    # (gas_baseline) будет набран по ещё не устоявшемуся сигналу.
    # Дальше естественный дрейф слоя вверх будет трактоваться трекером как загрязнение,
    # и оценка качества воздуха будет систематически занижена до ближайшего
    # пересчёта baseline.
    # Поэтому burn-in стартует после этого блока: трекер начинает набирать эталон
    # уже по стабилизированному сигналу.

    # burn-in трекера - это его стартовый калибровочный период, во время которого трекер ещё не выдаёт оценку качества воздуха,
    # а только набирает последние отсчёты сопротивления и усредняет их, чтобы зафиксировать эталон чистого воздуха (gas_baseline).

    # burn-in делает трекер AirQualityIndex. Пока счетчик burn_in_remaining > 0, трекер набирает окно последних отсчётов.
    # Пока идёт burn-in , tracker.update(...) возвращает None, и в main.py печатается 'Air quality: warming up... (burn-in remaining: N)'.
    # Когда счётчик доходит до нуля - baseline (среднее последних отсчётов) считается установленным, начинается расчёт AQI.
    # Длительность burn-in вычисляется из BURN_IN_TIME_S и фактического периода (см. вывод в консоль при старте).
    # Если хвост burn-in попал на ещё нестабилизированный датчик (первичные минуты после включения) - эталон занижен,
    # и дальше весь дрейф вверх будет читаться как 'загрязнение', занижая AQI до ближайшего пересчёта baseline.

    for i in range(REPEAT_COUNT):
        if bgas:
            bme.heater_enable_set_point(gas_id=default_gas_id, run_gas_conversion=True)

        # Запуск измерения
        bme.start_measurement()

        # Ожидание завершения измерения (в мс + запас 50 мс)
        # get_measure_duration возвращает микросекунды, делю 1000
        wait_time_ms = SLEEP_MARGIN_MS + bme.get_measure_duration(include_wait_time=True) // 1000
        # print(f"wait_time_ms: {wait_time_ms}")
        time.sleep_ms(wait_time_ms)

        # 6. Чтение данных (температуру всегда читаем первой!)
        t = bme.get_temperature()
        h = bme.get_humidity()
        pas = bme.get_pressure()

        print(f"[{i + 1}] T={t:.2f} гр. Ц.; H={h:.2f} %; P={pas:.2f} Pa;")

        if bgas:
            gas_valid, heat_stab = bme.get_gas_valid_status()
            if heat_stab and gas_valid:
                gas = bme.get_gas()
                print(f"    -> Gas Resistance: {gas:.2f} Ohm")
            else:
                print(f"    -> Gas: Not valid (heat_stab={heat_stab}, gas_valid={gas_valid})")

    print("\n" + "=" * 50)
    print("--- Использование итератора ---")
    print("=" * 50)

    # политика сохранения эталонного состояния в файл
    stability = BaselineStability(BASELINE_STABLE_EPS, MIN_STABLE_WINDOWS, tracker.gas_baseline())
    clean_air = CleanAirStreak(MIN_CLEAN_SERIES, CLEAN_AQI_THRESHOLD, FLAT_WINDOW)
    gate = SnapshotGate(clean_air, stability, FLATNESS_EPS, BASELINE_GAP_EPS,
                        MAX_CLEAN_SAVES, MAX_SAVE_FAILS)
    gas_guard = InvalidGasGuard(round(GAS_GUARD_TIME_S * cycles_per_second))

    # номер измерения для журнала
    cycle = 0
    burn_in_saved = tracker.get_burn_in_cycles() == 0
    # Причина выхода (для финальной строки лога):
    #   None - цикл завершился сам, по одному из двух условий while:
    #          * "сделаны все чистые снимки" - gate.is_done() истинно,
    #            то есть набрано нужное число подтверждённых снимков эталона;
    #          * "бюджет циклов" - cycle достиг MAX_MAIN_CYCLES. Это предел числа
    #            итераций главного цикла, вычисленный из SESSION_TIME_S и
    #            фактического периода датчика (защита от бесконечной сессии);
    #   "Interrupted by user" - нажали Ctrl-C;
    #   "too many invalid gas readings" - сработал InvalidGasGuard: защита от
    #          зависшего/неисправного газового датчика (слишком много неверных
    #          отсчётов подряд);
    #   "state save failed" - запись снимка провалилась MAX_SAVE_FAILS раз
    #          подряд (сбои flash); сессия остановлена досрочно.
    exit_reason = None
    start_t = time.ticks_ms()

    # Правильная последовательность для этого драйвера: запуск -> ожидание -> next(bme)
    try:
        while not gate.is_done() and cycle < MAX_MAIN_CYCLES:
            cycle += 1
            # Запускаю измерение
            bme.start_measurement()

            # Жду завершение
            wait_time_ms = SLEEP_MARGIN_MS + bme.get_measure_duration(include_wait_time=True) // 1000
            time.sleep_ms(wait_time_ms)

            # Читаю новые данные итератором
            hum, press, temp, gas = next(bme)

            print(f"[{cycle}] T={temp:.2f} гр. Ц.; H={hum:.2f} %; P={press:.2f} Pa; Gas={gas:.2f} Ohm")

            if not math.isfinite(gas):
                gas_valid, heat_stab = bme.get_gas_valid_status()
                print(f"    -> Gas invalid! gas_valid={gas_valid}, heat_stab={heat_stab}")
                if not gas_guard.update(False):
                    print("    -> Too many invalid gas readings in a row, stopping")
                    exit_reason = "too many invalid gas readings"
                    break
                continue

            gas_guard.update(True)

            # Во время burn-in трекер возвращает None!
            result = tracker.update(temp, hum, gas)
            if result is None:
                remaining = tracker.get_burn_in_cycles()
                # Печатаю раз в N циклов
                if remaining % 100 == 0:
                    print(f"    -> Air quality: warming up... (burn-in remaining: {remaining})")
                if remaining == 0 and not burn_in_saved:
                    burn_in_saved = True
                    # Первый снимок эталона: burn-in произведен. Сохраняю
                    # безусловно; статус не проверяю - потеря ограничена
                    # периодом чекпойнта.
                    save_state(tracker, "burn-in complete")
                elif remaining > 0 and remaining % BURN_IN_SAVE_PERIOD == 0:
                    # контрольная точка прогрева: сохраняю, чтобы потеря питания не
                    # откатывала прогресс на ноль.
                    save_state(tracker, f"burn-in checkpoint (remaining {remaining})")
                continue

            # Обновление значений сторожей снимка.
            gate.update(result, tracker.get_gas_recal_step() == 0)

            print(
                f"    -> Quality: {result.air_quality:.1f}% "
                f"(accuracy={result.accuracy}, "
                f"streak={clean_air.get_n()}/{MIN_CLEAN_SERIES}, "
                f"comp_gas={result.comp_gas:.1f} Ohm, "
                f"baseline={result.gas_baseline:.1f} Ohm, "
                f"abs_hum={result.absolute_humidity:.2f} g/m3)"
            )

            if gate.is_ready():
                status = save_state(tracker, f"clean air snapshot (cycle {cycle})")
                if status == SAVE_WRITTEN or status == SAVE_UNCHANGED:
                    # файл актуален: записан сейчас либо не менялся с последней
                    # успешной записи в этом сеансе - снимок подтверждён.
                    # Наличие файла на диске не проверяется (см. save_to_file).
                    gate.note_saved()
                elif status == SAVE_EMPTY:
                    # нечего сохранять - это не сбой записи
                    pass
                elif gate.note_save_failed():
                    exit_reason = "state save failed"
                    break

    except KeyboardInterrupt:
        print("\nInterrupted by user")
        exit_reason = "Interrupted by user"
    finally:
        elapsed_ms = time.ticks_diff(time.ticks_ms(), start_t)
        actual_period_ms = elapsed_ms / cycle if cycle > 0 else 0.0
        reason = exit_reason
        if reason is None:
            if gate.is_done():
                reason = "Max clean snapshots reached."
            elif cycle >= MAX_MAIN_CYCLES:
                reason = "Cycle budget."
            else:
                reason = "Main loop ended."

        snap = f"snapshots {gate.get_clean_saves()}/{MAX_CLEAN_SAVES}"
        if actual_period_ms > 0:
            minutes, seconds = divmod(elapsed_ms // MS_PER_SECOND, SECONDS_PER_MINUTE)
            print(f"\nExit: {reason} after {cycle} cycles, {snap} "
                  f"({minutes} min {seconds:02d} s, period {actual_period_ms:.0f} ms/cycle "
                  f"(calc {period_ms:.0f}), ~{MS_PER_SECOND / actual_period_ms:.1f} Hz)")
        else:
            print(f"\nExit: {reason} after {cycle} cycles, {snap}")

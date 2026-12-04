# MIT license
# Copyright (c) 2022-2026 Roman Shevchik
import math
import time
from micropython import const
from machine import I2C, SoftI2C, Pin
from air_quality.tracker import AirQualityIndex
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


class BaselineStability:
    """Следит за устоявшимся эталоном (gas_baseline).

    Признак готовности - не максимум значения, а равнина на высоком уровне. Общий дрейф baseline за серию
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


class CleanAirStreak:
    """Счётчик чистых замеров подряд - сторож снимка эталона.

    Термины: "чистый замер", "снимок эталона", "эталон чистоты (baseline)",
    "gap", "плоскость" - определены в справочнике терминов (glossary.md),
    разделы "Калибровка и эталон" и "Условия снимка эталона".

    Класс накапливает серию чистых замеров. Замер, не прошедший хотя бы одно из
    двух условий чистого замера (accuracy = 3 и качество воздуха не ниже
    порога), разрывает серию: счётчик и вся накопленная статистика
    сбрасываются (reset()). Снимок эталона main.py делает только когда
    одновременно выполнены все три условия:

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


def save_state(_tracker: AirQualityIndex, reason_val: str = "unknown") -> bool:
    try:
        ret_val = _tracker.save_to_file(AQI_STATE_FILE)
        if ret_val:
            print(f"AQI state saved to file: {AQI_STATE_FILE} ({reason_val})")
        else:
            print("AQI state not saved: no data yet")
        return ret_val
    except Exception as ex:
        print(f"Warning: failed to save AQI state: {ex}")
        return False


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

    # Конец первого цикла. Теперь настраиваю нагреватель и включаем измерение сопротивления датчика газа.
    # heater_enable() устанавливает бит run_gas=1 и сбрасывает бит heat_off=0 (только кэш!).
    # Профили res_heat/gas_wait/idac в кэше пустые - их установит метод heater_set_point.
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
        print(f"AQI state loaded from {AQI_STATE_FILE} (accuracy: {tracker.get_accuracy()}/3)")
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
    gas_guard = InvalidGasGuard(200)

    # номер измерения для журнала
    cycle = 0
    # Счётчик сделанных чистых снимков
    clean_saves = 0
    burn_in_saved = tracker.get_burn_in_cycles() == 0
    # Причина выхода (для финальной строки лога):
    #   None - цикл завершился сам, по одному из двух условий while:
    #          * "сделаны все чистые снимки" - clean_saves достиг MAX_CLEAN_SAVES,
    #            то есть набрано нужное число подтверждённых снимков эталона;
    #          * "бюджет циклов" - cycle достиг MAX_MAIN_CYCLES. Это предел числа
    #            итераций главного цикла, вычисленный из SESSION_TIME_S и
    #            фактического периода датчика (защита от бесконечной сессии);
    #   "interrupted by user" - нажали Ctrl-C;
    #   "too many invalid gas readings" - сработал InvalidGasGuard: защита от
    #          зависшего/неисправного газового датчика (слишком много неверных
    #          отсчётов подряд).
    exit_reason = None
    start_t = time.ticks_ms()

    # Правильная последовательность для этого драйвера: запуск -> ожидание -> next(bme)
    try:
        while clean_saves < MAX_CLEAN_SAVES and cycle < MAX_MAIN_CYCLES:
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
                    # Первый снимок эталона: burn-in произведен. Файл перезапишется,
                    # только если burn-in проходил в заведомо чистом воздухе!
                    save_state(tracker, "burn-in complete")
                continue

            # Подсчет
            # Значение result.gas_baseline здесь свежее
            if tracker.get_gas_recal_step() == 0:
                stability.update(result.gas_baseline)

            gap = abs(result.comp_gas - result.gas_baseline) / result.gas_baseline
            clean_air.update(result.accuracy, result.air_quality, gap, result.comp_gas)

            print(
                f"    -> Quality: {result.air_quality:.1f}% "
                f"(accuracy={result.accuracy}, "
                f"comp_gas={result.comp_gas:.1f} Ohm, "
                f"baseline={result.gas_baseline:.1f} Ohm, "
                f"abs_hum={result.absolute_humidity:.2f} g/m3)"
            )

            if (clean_air.is_ready()
                    and clean_air.is_flat(FLATNESS_EPS)
                    and clean_air.gap_mean() < BASELINE_GAP_EPS
                    and stability.is_ready()):
                if save_state(tracker, f"clean air snapshot (cycle {cycle})"):
                    clean_air.reset()
                    clean_saves += 1

    except KeyboardInterrupt:
        print("\nInterrupted by user")
        exit_reason = "interrupted by user"
    finally:
        elapsed_ms = time.ticks_diff(time.ticks_ms(), start_t)
        actual_period_ms = elapsed_ms / cycle if cycle > 0 else 0.0
        reason = exit_reason
        if reason is None:
            if clean_saves >= MAX_CLEAN_SAVES:
                reason = "max clean snapshots reached"
            elif cycle >= MAX_MAIN_CYCLES:
                reason = "cycle budget"
            else:
                reason = "loop ended"

        if actual_period_ms > 0:
            minutes, seconds = divmod(elapsed_ms // MS_PER_SECOND, SECONDS_PER_MINUTE)
            print(f"\nExit: {reason} after {cycle} cycles "
                  f"({minutes} min {seconds:02d} s, period {actual_period_ms:.0f} ms/cycle "
                  f"(calc {period_ms:.0f}), ~{MS_PER_SECOND / actual_period_ms:.1f} Hz)")
        else:
            print(f"\nExit: {reason} after {cycle} cycles")

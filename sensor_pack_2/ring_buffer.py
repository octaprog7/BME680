# MIT license
# Copyright (c) 2022-2026 Roman Shevchik
import array


class RingBuffer:
    """Кольцевой буфер фиксированного размера для float значений.

    Значения хранятся в порядке добавления: индекс 0 - самое старое из хранимых,
    индекс len(buf) - 1 - последнее добавленное.
    """

    __slots__ = ('_buf', '_maxlen', '_head', '_size')

    def __init__(self, maxlen: int):
        if maxlen <= 0:
            raise ValueError("maxlen must be positive!")
        self._buf = array.array('f', [0.0] * maxlen)
        self._maxlen = maxlen
        self._head = 0
        self._size = 0

    def push(self, value: float):
        """Записывает значение, при заполнении перезаписывает самое старое."""
        self._buf[self._head] = value
        self._head += 1
        if self._head >= self._maxlen:
            self._head = 0
        if self._size < self._maxlen:
            self._size += 1

    def __len__(self) -> int:
        return self._size

    def __getitem__(self, index: int) -> float:
        """Значение по индексу в порядке добавления: 0 - самое старое из хранимых.
        Отрицательные индексы допустимы: -1 - последнее добавленное."""
        if index < 0:
            index += self._size
        if index < 0 or index >= self._size:
            raise IndexError("index out of range")
        start = self._head if self._size == self._maxlen else 0
        i = start + index
        if i >= self._maxlen:
            i -= self._maxlen
        return self._buf[i]

    def clear(self):
        """Сброс буфера. Массив не затирается: за пределами _size данных нет."""
        self._head = 0
        self._size = 0

    def to_list(self) -> list:
        """Список значений в порядке добавления: от самого старого из хранимых к последнему добавленному.
        Выделяет ОЗУ под список."""
        if self._size < self._maxlen:
            return list(self._buf[:self._size])
        return list(self._buf[self._head:]) + list(self._buf[:self._head])

class MeanRingBuffer(RingBuffer):
        """Кольцевой буфер со скользящим средним.
        Ведёт накопленную сумму, отвечает за правильность хранимых данных."""

        __slots__ = ('_sum',)

        def __init__(self, maxlen: int):
            RingBuffer.__init__(self, maxlen)
            self._sum = 0.0

        def push(self, value: float):
            h = self._head
            # при пустом буфере вычислять нечего
            old = self._buf[h] if self._size == self._maxlen else 0.0
            RingBuffer.push(self, value)
            self._sum += self._buf[h] - old

        def mean(self) -> float:
            """Среднее арифметическое значений. O(1)."""
            if self._size == 0:
                return 0.0
            return self._sum / self._size

        def clear(self):
            RingBuffer.clear(self)
            self._sum = 0.0
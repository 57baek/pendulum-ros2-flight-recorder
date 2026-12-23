"""The bad sensor line between the rod and the controller.

Order of events for each reading:
    1. noise   the sensor adds Gaussian noise
    2. delay   the reading arrives a fixed number of steps late
    3. drop    the reading is lost, and the controller keeps the last one it got
"""
from collections import deque

import numpy as np  # type: ignore

from .settings import RATE_NOISE_RATIO


class FaultyLine:
    """delay_steps (1), noise (rad, std of the angle noise), drop (1, chance to lose a reading)."""

    def __init__(self, delay_steps: int = 0, noise: float = 0.0, drop: float = 0.0, seed: int = 0):
        if delay_steps < 0 or noise < 0 or not 0 <= drop < 1:
            raise ValueError("need delay_steps >= 0, noise >= 0 and 0 <= drop < 1")
        self.delay_steps, self.drop = delay_steps, drop
        self.noise_std = noise * np.array([1.0, 1.0, RATE_NOISE_RATIO, RATE_NOISE_RATIO])
        self.rng = np.random.default_rng(seed)
        self.pipe: deque = deque()
        self.last_received = None

    def send(self, state: np.ndarray) -> np.ndarray:
        """Put one true state in, get what the controller receives this step."""
        if self.last_received is None:
            # before release the rod is held still, so the line is full of start readings
            self.pipe.extend(self._measure(state) for _ in range(self.delay_steps))
        self.pipe.append(self._measure(state))
        arrived = self.pipe.popleft()
        lost = self.rng.random() < self.drop
        if self.last_received is None or not lost:
            self.last_received = arrived
        return self.last_received.copy()

    def _measure(self, state):
        return state + self.noise_std * self.rng.standard_normal(4)

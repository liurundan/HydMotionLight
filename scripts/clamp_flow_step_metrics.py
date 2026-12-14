"""Offline diagnostics for 1 ms clamp pressure traces."""

from math import isfinite


def flow_step_events(u_rpm, pressure_bar) -> list[tuple[int, int]]:
    """Return zero-based (first falling sample, first recovery) pairs."""
    n = len(u_rpm)
    if n != len(pressure_bar):
        raise ValueError("speed and pressure traces must have equal lengths")
    if not all(isfinite(v) for trace in (u_rpm, pressure_bar) for v in trace):
        raise ValueError("speed and pressure samples must be finite")

    events = []
    i = 0
    while i + 1 < n:
        peak = u_rpm[i]
        rising = i == 0 or u_rpm[i - 1] < peak
        while i + 1 < n and u_rpm[i + 1] == peak:
            i += 1
        next_i = i + 1
        if rising and next_i < n and u_rpm[next_i] < peak:
            dropped = False
            for j in range(next_i, min(n, i + 51)):
                if peak - u_rpm[j] >= 300:
                    dropped = True
                elif dropped and abs(peak - u_rpm[j]) <= 20:
                    window = pressure_bar[i:j + 1]
                    if max(window) - min(window) >= 10:
                        events.append((i + 1, j))
                        next_i = j
                    break
        i = next_i
    return events

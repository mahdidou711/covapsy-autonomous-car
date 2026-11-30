"""Non-blocking reading of lidar scans."""

import time  # monotonic timestamps
from collections import deque  # sliding window for the rate
from typing import Deque, List, Optional, Tuple  # return types
import config  # lidar parameters
from lidar_thread import Lidar360  # source of the published scans


class LidarConsumer:
    def __init__(self, lidar: Lidar360):
        self.lidar = lidar  # source lidar thread
        self._last_id: int = -1  # last scan already consumed

        self._hist: Deque[Tuple[float, int]] = deque()  # history for the rate
        self._rate_hz: float = 0.0  # estimated revolutions per second

        self._tw_s: float = float(getattr(config, "LIDAR_RATE_WIN_S", 2.0))  # rate window

    def _update_rate(self, now: float, sid: int):
        # Push the current scan to estimate the number of revolutions per second.
        self._hist.append((now, sid))  # append the current scan to the history

        t_min = now - self._tw_s  # lower bound of the window
        while self._hist and self._hist[0][0] < t_min:
            self._hist.popleft()  # drop entries that are too old

        if len(self._hist) >= 2:
            # Compute the rate from the first and last retained scans.
            t0, id0 = self._hist[0]  # oldest retained entry
            t1, id1 = self._hist[-1]  # newest retained entry
            dt = t1 - t0  # duration of the useful window
            did = id1 - id0  # number of scans in the window
            if dt > 0 and did >= 0:
                self._rate_hz = did / dt  # estimated rate in revolutions per second

    def poll(self) -> Tuple[bool, int, float, Optional[List[int]], float]:
        """Return fresh, id, age, scan, and estimated rate."""
        now = time.monotonic()  # current time
        sid, ts, scan = self.lidar.get_latest_scan()  # last published scan

        if sid > 0:
            self._update_rate(now, sid)  # update the rate if a scan exists

        age = now - ts if ts > 0 else 1e9  # infinite age until a scan exists

        # A fresh scan must be both new and recent enough.
        is_new = (sid != self._last_id) and (sid > 0)  # new revolution available
        if is_new:
            self._last_id = sid  # remember the last scan seen

        fresh = is_new and (age <= config.LIDAR_FRESH_MAX_S)  # new and recent enough
        if fresh:
            return True, sid, age, scan, self._rate_hz  # usable scan
        return False, sid, age, None, self._rate_hz  # never use a stale scan

"""360-degree lidar acquisition thread."""

import threading  # acquisition thread
import time  # timestamps and delays
from typing import List, Optional, Tuple  # internal types
from rplidar import RPLidar, RPLidarException  # RPLidar driver


class Lidar360:
    """Continuous acquisition that publishes a scan[360]."""

    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 256000):
        self.port = port  # lidar serial port
        self.baudrate = baudrate  # lidar serial baud rate

        self._th: Optional[threading.Thread] = None  # Python acquisition thread
        self._stop_evt = threading.Event()  # stop request

        # Published scan: 0=front, 90=left, 270=right.
        self._scan: List[int] = [0] * 360  # full distance array
        self._scan_id: int = 0  # published scan counter
        self._scan_ts: float = 0.0  # publication time of the last scan

        # Lock shared between the lidar thread and the consumer.
        self._lock = threading.Lock()  # protects the shared fields
        self._running: bool = False  # thread state
        self._reconnects: int = 0  # reconnection count
        self._last_error: str = ""  # last error message

        self._sleep_on_error_s = 0.5  # delay before reconnecting

    def start(self):
        if self._th is not None:
            return  # already started
        self._stop_evt.clear()  # reset the stop flag
        # daemon=True so the program can exit.
        self._th = threading.Thread(target=self._run, daemon=True)  # worker thread
        self._th.start()  # actual start

    def stop(self):
        self._stop_evt.set()  # request loop exit
        if self._th is not None:
            # Timeout to avoid a shutdown blocked on the serial port.
            self._th.join(timeout=3.0)  # bounded wait for the thread
        self._th = None  # thread released

    def status(self) -> Tuple[bool, int, str]:
        with self._lock:
            return self._running, self._reconnects, self._last_error  # thread-safe snapshot

    def get_latest_scan(self) -> Tuple[int, float, List[int]]:
        with self._lock:
            # Defensive copy of the published scan.
            return self._scan_id, self._scan_ts, list(self._scan)  # copy of the current scan

    def _publish(self, scan_mm: List[int]):
        with self._lock:
            self._scan = list(scan_mm)  # replace the current scan
            # Increment on every published full revolution.
            self._scan_id += 1  # new scan available
            self._scan_ts = time.monotonic()  # publication timestamp

    def _set_err(self, msg: str):
        with self._lock:
            self._last_error = msg  # remember the last error

    def _set_running(self, v: bool):
        with self._lock:
            self._running = v  # expose the thread state

    def _cleanup(self, lidar: Optional[RPLidar]):
        # Stop the driver cleanly if the object was created.
        try:
            if lidar is not None:
                lidar.stop()  # stop scanning on the driver side
        except Exception:
            pass
        try:
            if lidar is not None:
                lidar.stop_motor()  # stop the lidar motor
        except Exception:
            pass
        try:
            if lidar is not None:
                lidar.disconnect()  # close the port
        except Exception:
            pass

    def _run_once(self):
        lidar = None  # driver instance local to this cycle
        try:
            lidar = RPLidar(self.port, baudrate=self.baudrate, timeout=2)  # open the driver

            # Explicit connection if the driver requires it.
            try:
                lidar.connect()  # some drivers require connect()
            except Exception:
                pass  # tolerate already connected drivers

            lidar.start_motor()  # start rotation
            time.sleep(0.5)  # let the motor spin up

            # One full revolution is published per iteration.
            for scan in lidar.iter_scans(max_buf_meas=500, min_len=5, scan_type='express'):
                if self._stop_evt.is_set():
                    break  # exit requested

                # Rebuild a full revolution over 360 indices from the raw measurements.
                scan_mm = [0] * 360  # new empty revolution
                for quality, angle, dist in scan:
                    # Ignore invalid measurements.
                    if quality == 0 or dist <= 0:
                        continue
                    # Left/right mirror to recover the runtime convention:
                    # 0 = front, 90 = left, 270 = right on the car.
                    idx = (-int(round(angle))) % 360  # lidar angle -> scan index
                    d = int(dist)  # integer distance in mm
                    # Keep the closest measurement if several points fall on the same degree.
                    if scan_mm[idx] == 0 or d < scan_mm[idx]:
                        scan_mm[idx] = d  # keep the smallest measurement per degree

                self._publish(scan_mm)  # make the scan visible to the consumer

        finally:
            self._cleanup(lidar)  # cleanup even on error

    def _run(self):
        self._set_running(True)  # thread declared active
        self._set_err("")  # reset the current error
        try:
            while not self._stop_evt.is_set():
                try:
                    self._run_once()  # attempt a full acquisition cycle
                except RPLidarException as e:
                    # Driver errors trigger a reconnection after a delay.
                    with self._lock:
                        self._reconnects += 1  # reconnect counter
                    self._set_err(f"RPLidarException: {e}")  # known driver error
                    time.sleep(self._sleep_on_error_s)  # wait before retrying
                except Exception as e:
                    # Same recovery strategy for other unexpected errors.
                    with self._lock:
                        self._reconnects += 1  # reconnect counter
                    self._set_err(f"{type(e).__name__}: {e}")  # generic error
                    time.sleep(self._sleep_on_error_s)  # wait before retrying
        finally:
            self._set_running(False)  # thread declared stopped

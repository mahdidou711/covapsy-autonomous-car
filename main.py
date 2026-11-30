"""CoVAPSy main driving loop."""

from __future__ import annotations  # deferred annotations for typing

import csv  # driving log
import signal  # clean shutdown on SIGINT/SIGTERM
import threading  # sonar thread
import time  # timestamps and delays
from typing import Iterable, Optional  # helper types

import config  # active runtime parameters
from actuators import Actuators  # servo + ESC + blocking reverse
from lidar_consumer import LidarConsumer  # non-blocking scan reading
from lidar_thread import Lidar360  # lidar acquisition thread
from navigation import calculer_direction, calculer_vitesse, get_lateral_means  # active pure navigation

sonar_module = None  # conditional import of the rear sonar
if getattr(config, "SONAR_ACTIF", False):
    import sonar as sonar_module


def _iter_front_indices(half_angle_deg: int) -> Iterable[int]:
    """Front sector indices with 360-degree wrap-around."""
    # Sweep the end of the array first to cover the left half of the front sector.
    for idx in range(360 - half_angle_deg, 360):  # left part of the front sector
        yield idx  # indices 360-N ... 359
    # Then restart at 0 to cover the right half.
    for idx in range(0, half_angle_deg + 1):  # right part of the front sector
        yield idx  # indices 0 ... N


def _min_valid_distance(scan: list[int], indices: Iterable[int]) -> Optional[int]:
    """Minimum distance > 0 over a list of indices."""
    minimum = None  # no valid measurement found yet
    for idx in indices:  # iterate over the useful indices
        dist = scan[idx]  # raw lidar distance in mm
        if dist > 0 and (minimum is None or dist < minimum):
            minimum = dist  # keep the smallest valid distance
    return minimum  # None if everything is 0


def _compute_front_min(scan: Optional[list[int]], half_angle_deg: Optional[int] = None) -> Optional[int]:
    """Minimum distance in the front sector."""
    if scan is None:
        return None  # no scan available
    if half_angle_deg is None:
        half_angle_deg = config.FRONT_SECTOR_HALF  # default front half-angle
    return _min_valid_distance(scan, _iter_front_indices(int(half_angle_deg)))  # front minimum


def _write_log(
    log_writer: csv.writer,
    log_file,
    moyenne_gauche: Optional[float],
    moyenne_droite: Optional[float],
    fresh: bool,
    ticks_sans_scan: int,
    front_min: Optional[int],
    angle: float,
    vitesse: float,
):
    """Write one CSV row and force a flush."""
    # Write one full telemetry row for each control tick.
    log_writer.writerow(
        [
            round(time.monotonic(), 3),  # monotonic time
            round(moyenne_gauche, 3) if moyenne_gauche is not None else -1,  # left side mean
            round(moyenne_droite, 3) if moyenne_droite is not None else -1,  # right side mean
            round(angle, 3),  # commanded angle
            round(vitesse, 3),  # commanded speed
            front_min if front_min is not None else -1,  # -1 if the front is empty
            int(fresh),  # 1 if the scan of this tick is fresh
            ticks_sans_scan,  # ticks since the last fresh scan
        ]
    )
    log_file.flush()  # write to disk immediately


def main():
    """Runtime entry point."""
    lidar = Lidar360(config.PORT, config.BAUDRATE)  # lidar thread
    consumer = LidarConsumer(lidar)  # non-blocking consumer
    act = Actuators()  # servo/ESC outputs
    stop_event = threading.Event()  # stop requested

    lidar.start()  # start acquisition

    if sonar_module:
        # The sonar thread runs in parallel until a stop is requested.
        threading.Thread(
            target=sonar_module.sonar_thread_func,  # rear sonar loop
            args=(stop_event,),  # share the stop_event
            daemon=True,  # does not block exit
        ).start()  # start the sonar thread

    def shutdown(signum, frame):
        stop_event.set()  # request a clean stop

    signal.signal(signal.SIGINT, shutdown)  # Ctrl+C
    signal.signal(signal.SIGTERM, shutdown)  # external stop

    log_file = None  # defined before the try for the finally block
    try:
        log_file = open("run_log.csv", "w", newline="")  # simple per-tick log
        log_writer = csv.writer(log_file)  # CSV writer
        log_writer.writerow(
            ["t", "moyenne_gauche", "moyenne_droite", "angle", "vitesse", "front_min", "fresh", "ticks_sans_scan"]
        )  # CSV header

        time.sleep(2.0)  # let the lidar publish its first scans
        print("Lidar started, driving begins.")

        stuck_count = 0  # counter used only if STUCK_RECOVERY_ACTIVE
        cooldown = 0  # immunity after a reverse
        ticks_sans_scan = 0  # lidar fail-safe
        last_scan = None  # last usable scan
        angle_commande = 0.0  # logged angle
        e_dir_prev = 0.0     # steering error at the previous tick (D term)
        vitesse_commandee = 0.0  # logged speed
        lidar_timeout_reported = False  # avoid flooding the safety message

        while not stop_event.is_set():
            t0 = time.monotonic()  # start of the current tick
            fresh, _sid, _age, fresh_scan, _rate = consumer.poll()  # read the latest scan

            if fresh and fresh_scan is not None:
                last_scan = fresh_scan  # remember the last fresh scan
                ticks_sans_scan = 0  # reset the fail-safe
                lidar_timeout_reported = False  # a fresh scan re-arms the safety message
            else:
                ticks_sans_scan += 1  # missing fresh scan

            # Reuse the last valid scan if the fallback option is enabled.
            scan = last_scan if config.LIDAR_REUSE_LAST_SCAN else fresh_scan  # fallback strategy
            lidar_perime = scan is None or ticks_sans_scan >= config.LIDAR_TIMEOUT_TICKS  # no reliable scan left
            front_min = _compute_front_min(scan)  # useful front minimum, including on a stored scan
            moyenne_gauche, moyenne_droite = get_lateral_means(scan)  # field tuning metrics

            angle_commande = 0.0  # safe default value
            vitesse_commandee = 0.0  # safe default value

            if lidar_perime:
                act.set_vitesse(0.0)   # stop propulsion if the lidar is lost
                act.set_direction(0.0)  # straight wheels for safety
                e_dir_prev = 0.0       # reset the derivative: avoids a spike when the lidar returns
                if not lidar_timeout_reported:
                    print("[SAFETY] Stale lidar data, propulsion stopped.")
                    lidar_timeout_reported = True
            else:
                recovery_triggered = False  # no reverse on this tick by default

                if config.STUCK_RECOVERY_ACTIVE:
                    # The cooldown prevents an immediate new reverse.
                    if cooldown > 0:
                        cooldown -= 1  # decrement the post-reverse immunity
                        stuck_count = 0  # no detection during the cooldown
                    else:
                        # Increment the counter if a close obstacle stays in front.
                        if front_min is not None and front_min < config.STUCK_DIST_MM:
                            stuck_count += 1  # persistent front obstacle
                        else:
                            stuck_count = max(0, stuck_count - 1)  # soft decrement

                    if stuck_count >= config.STUCK_TICKS:
                        print("[STUCK] Reverse triggered")
                        act.set_vitesse(0.0)  # stop before reversing
                        angle_recul = act.reculer(scan=last_scan)  # blocking reverse with angle choice
                        print(f"[STUCK] Reverse complete, angle={angle_recul:+.1f}°")
                        cooldown = config.STUCK_COOLDOWN_TICKS  # immunity after a reverse
                        stuck_count = 0   # reset the counter
                        e_dir_prev = 0.0  # reset the derivative: avoids a spike after the reverse
                        recovery_triggered = True  # no forward command on this tick

                if not recovery_triggered:
                    # Send the normal commands only if no reverse was started on this tick.
                    angle_commande, e_dir_prev = calculer_direction(  # active steering (PD + anticipation)
                        scan, config.NAV_K, config.NAV_EPS,
                        kd=config.NAV_KD, e_prev=e_dir_prev, dt=config.DT_S,
                        k_ahead=config.NAV_K_AHEAD,
                    )
                    vitesse_commandee = calculer_vitesse(scan, front_min)  # active speed
                    act.set_direction(angle_commande)  # apply steering
                    act.set_vitesse(vitesse_commandee)  # apply propulsion

            _write_log(
                log_writer,
                log_file,
                moyenne_gauche,
                moyenne_droite,
                fresh,
                ticks_sans_scan,
                front_min,
                angle_commande,
                vitesse_commandee,
            )  # CSV

            dt_ecoule = time.monotonic() - t0  # actual tick duration
            dt_restant = config.DT_S - dt_ecoule  # 50 Hz regulation
            if dt_restant > 0:
                time.sleep(dt_restant)  # wait for the next tick

    finally:
        # Always stop the threads and outputs, even on exception.
        stop_event.set()  # ask the threads to stop
        act.stop()  # cut servo and ESC
        lidar.stop()  # stop the lidar thread
        if log_file:
            try:
                log_file.close()  # close the CSV
            except Exception:
                pass


if __name__ == "__main__":
    main()  # direct script launch

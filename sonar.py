"""SRF10 rear sonar reading."""

import smbus2  # I2C access to the SRF10
import threading  # lock and stop_event
import time  # measurement delays

sonar_data = {"arriere_cm": None}  # last rear distance in cm
sonar_lock = threading.Lock()  # protects the shared data


def sonar_thread_func(stop_event: threading.Event):
    """Rear measurement loop."""
    bus_number = 1  # main I2C bus of the Raspberry Pi
    address = 0x70  # default I2C address of the SRF10

    while not stop_event.is_set():
        try:
            # Open the bus only for the duration of one full measurement.
            with smbus2.SMBus(bus_number) as bus:  # open the bus on every loop
                # New measurement in cm.
                bus.write_byte_data(address, 0x00, 0x51)  # "range in cm" command
                time.sleep(0.07)  # SRF10 conversion delay
                high = bus.read_byte_data(address, 0x02)  # high byte
                low = bus.read_byte_data(address, 0x03)  # low byte

            # Rebuild the 16-bit distance returned by the sensor.
            distance_cm = (high << 8) | low  # 16-bit reconstruction in cm

            with sonar_lock:
                sonar_data["arriere_cm"] = distance_cm  # thread-safe publication

            time.sleep(0.01)  # short pause between measurements

        except Exception as e:
            print(f"[sonar] thread error: {type(e).__name__}: {e}")  # simple diagnostic
            with sonar_lock:
                sonar_data["arriere_cm"] = None  # invalid data on bus error
            time.sleep(0.07)  # avoid an error loop that is too fast


def get_sonar_arriere():
    """Return the latest rear distance."""
    with sonar_lock:
        return sonar_data["arriere_cm"]  # thread-safe read

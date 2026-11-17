"""BLE transport for the ESP32-C2 IMU firmware.

The firmware exposes read/write characteristics rather than notifications, so
IMU data is polled from a background thread and delivered through callbacks.
"""

import asyncio
import struct
import threading

from bleak import BleakClient, BleakScanner


DEVICE_NAME = "ESP32C2-IMU"
IMU_CHARACTERISTIC_UUID = "beb5483f-36e1-4688-b7f5-ea07361b26a8"
CONTROL_CHARACTERISTIC_UUID = "beb54840-36e1-4688-b7f5-ea07361b26a8"
GRAVITY_MPS2 = 9.80665
POLL_INTERVAL_SECONDS = 0.02


class Esp32BleClient:
    """Manage ESP32-C2 scanning and a single BLE connection off the Qt thread."""

    def __init__(self, scan_callback, data_callback, state_callback):
        self._scan_callback = scan_callback
        self._data_callback = data_callback
        self._state_callback = state_callback
        self._stop_event = threading.Event()
        self._client = None
        self._loop = None

    def scan(self):
        threading.Thread(target=self._scan, daemon=True).start()

    def connect(self, address):
        self.disconnect()
        self._stop_event.clear()
        threading.Thread(target=self._run_connection, args=(address,), daemon=True).start()

    def disconnect(self):
        self._stop_event.set()
        if self._client is not None and self._loop is not None:
            try:
                asyncio.run_coroutine_threadsafe(self._client.disconnect(), self._loop)
            except Exception:
                # The connection task also closes the client in its finally block.
                pass

    def _scan(self):
        try:
            devices = asyncio.run(BleakScanner.discover(timeout=5.0))
            result = [
                {"name": device.name, "address": device.address}
                for device in devices
                if device.name == DEVICE_NAME
            ]
            self._scan_callback(result)
        except Exception as error:
            self._state_callback("error", "BLE scan failed: {}".format(error))
            self._scan_callback([])

    def _run_connection(self, address):
        asyncio.run(self._connection(address))

    async def _connection(self, address):
        self._loop = asyncio.get_running_loop()
        disconnected = asyncio.Event()

        def on_disconnect(_client):
            self._stop_event.set()
            self._loop.call_soon_threadsafe(disconnected.set)

        try:
            self._client = BleakClient(address, disconnected_callback=on_disconnect)
            await self._client.connect()
            if not self._client.is_connected:
                raise RuntimeError("BLE connection was not established")

            # 0x01 enables the firmware's attitude fusion task.
            await self._client.write_gatt_char(
                CONTROL_CHARACTERISTIC_UUID, b"\x01", response=True
            )
            self._state_callback("connected", "")

            while not self._stop_event.is_set() and not disconnected.is_set():
                payload = bytes(await self._client.read_gatt_char(IMU_CHARACTERISTIC_UUID))
                if len(payload) != 24:
                    raise ValueError("expected 24-byte IMU payload, received {} bytes".format(len(payload)))

                roll, pitch, yaw, ax, ay, az = struct.unpack("<6f", payload)
                # The GUI's calibration and test logic are expressed in G.
                self._data_callback({
                    "AccX": ax / GRAVITY_MPS2,
                    "AccY": ay / GRAVITY_MPS2,
                    "AccZ": az / GRAVITY_MPS2,
                    "Roll": roll,
                    "Pitch": pitch,
                    "Yaw": yaw,
                })
                await asyncio.sleep(POLL_INTERVAL_SECONDS)
        except Exception as error:
            if not self._stop_event.is_set():
                self._state_callback("error", "BLE connection failed: {}".format(error))
        finally:
            client = self._client
            self._client = None
            if client is not None and client.is_connected:
                try:
                    await client.write_gatt_char(CONTROL_CHARACTERISTIC_UUID, b"\x00", response=True)
                    await client.disconnect()
                except Exception:
                    pass
            self._loop = None
            self._state_callback("disconnected", "")

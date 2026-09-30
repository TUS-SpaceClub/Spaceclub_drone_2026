import asyncio
import struct

from bleak import BleakClient, BleakScanner


DEVICE_NAME = "Drone_XIAO_1"
RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"


def receive_data(characteristic, data: bytearray) -> None:
    if not data:
        return

    packet_type = chr(data[0])

    if packet_type == "D" and len(data) == 3:
        current_cm = struct.unpack_from("<H", data, 1)[0]
        print(f"[DISTANCE] {current_cm} cm")

    elif packet_type == "P" and len(data) == 13:
        x, y, z = struct.unpack_from("<fff", data, 1)
        print(
            f"[POSITION] x={x:.2f} m  y={y:.2f} m  "
            f"z={z:.2f} m  ekf_up={-z:.2f} m"
        )

    elif packet_type == "V" and len(data) == 13:
        vx, vy, vz = struct.unpack_from("<fff", data, 1)
        print(
            f"[VELOCITY] vx={vx:.2f} m/s  vy={vy:.2f} m/s  "
            f"vz={vz:.2f} m/s"
        )

    elif packet_type == "A":
        print(f"[BLE ACK] {bytes(data).decode('ascii', errors='replace')}")

    elif packet_type == "R":
        print("[READY] XIAO BLE ready")

    else:
        print(f"[UNKNOWN] {bytes(data).hex(' ')}")


async def main() -> None:
    print(f"{DEVICE_NAME} を検索しています...")
    device = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=10.0)

    if device is None:
        print("XIAOが見つかりませんでした")
        return

    print(f"発見: {device.name} {device.address}")

    async with BleakClient(device) as client:
        print("BLE接続成功")
        await client.start_notify(TX_UUID, receive_data)

        # PC -> XIAOへ安全な試験コマンドを送る
        print("[BLE TX] PING")
        await client.write_gatt_char(RX_UUID, b"PING", response=True)
        print("XIAOから A,PONG が返れば双方向通信成功です。終了は Ctrl+C")

        while True:
            await asyncio.sleep(1)


try:
    asyncio.run(main())
except KeyboardInterrupt:
    print("\n終了しました")

import asyncio, struct
from bleak import BleakClient, BleakScanner

EMG_SVC  = "eaeb58a7-ee79-4a15-8178-24671c8d4795"
EMG_DIAG = "eaeb58a8-ee79-4a15-8178-24671c8d4795"

FMT = "<IIIHBB"          # espejo exacto de struct emg_diag

def on_notify(_, data):
    seq, perdidas, descartadas, proc_us, cls, flags = struct.unpack(FMT, data)
    print(f"seq={seq:5d}  cls={cls}  perdidas={perdidas}  "
          f"descartadas={descartadas}  proc={proc_us} us")

async def main():
    dev = await BleakScanner.find_device_by_filter(
        lambda d, adv: EMG_SVC in [u.lower() for u in (adv.service_uuids or [])],
        timeout=10.0)
    if not dev:
        print("no encontrado"); return

    async with BleakClient(dev) as c:
        print(f"conectado, mtu={c.mtu_size}, esperando {struct.calcsize(FMT)} bytes\n")
        await c.start_notify(EMG_DIAG, on_notify)
        await asyncio.sleep(60)
        await c.stop_notify(EMG_DIAG)

asyncio.run(main())
import asyncio
from bleak import BleakClient, BleakScanner

EMG_SVC = "eaeb58a7-ee79-4a15-8178-24671c8d4795"

async def main():
    dev = await BleakScanner.find_device_by_filter(
        lambda d, adv: EMG_SVC in [u.lower() for u in (adv.service_uuids or [])],
        timeout=10.0)
    if not dev:
        print("no encontrado"); return

    async with BleakClient(dev) as c:
        print(f"conectado, mtu={c.mtu_size}\n")
        for svc in c.services:
            print(f"servicio  {svc.uuid}")
            for ch in svc.characteristics:
                print(f"  caract. {ch.uuid}  props={ch.properties}")
                for d in ch.descriptors:
                    print(f"    desc. {d.uuid}  handle={d.handle}")

asyncio.run(main())
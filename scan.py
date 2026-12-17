import asyncio
from bleak import BleakScanner

# el tuyo, de emg_proto.h, en minúsculas y con guiones
EMG_SVC_UUID = "eaeb58a7-ee79-4a15-8178-24671c8d4795"

async def main():
    print("escaneando 8 s...")
    found = await BleakScanner.discover(timeout=8.0, return_adv=True)

    for addr, (dev, adv) in found.items():
        uuids = [u.lower() for u in (adv.service_uuids or [])]
        if EMG_SVC_UUID in uuids:
            print()
            print("  ENCONTRADO")
            print(f"  identificador : {addr}")
            print(f"  nombre        : {adv.local_name}")
            print(f"  rssi          : {adv.rssi} dBm")
            print(f"  service_uuids : {adv.service_uuids}")
            return

    print(f"no apareció. {len(found)} dispositivos vistos:")
    for addr, (dev, adv) in found.items():
        print(f"  {addr}  {adv.local_name or '(sin nombre)'}  {adv.rssi} dBm")

asyncio.run(main())
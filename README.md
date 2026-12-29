# Drone ID plugin for SDR# (.NET 9)

Decodes the ID broadcasts of commercial drones and shows them on a map: type, signal strength, altitude, direction of travel and position.

**Status:** the decoders are tested against published recordings and generated signals. The plugin has not yet been confirmed inside SDR# with a live radio.

## Radio

Drones transmit at 2.4 and 5.8 GHz.

| Radio | What it receives |
|---|---|
| 20 MSPS, reaching 6 GHz (HackRF or similar) | Everything below |
| 10 to 19 MSPS | DJI DroneID, Bluetooth and Wi-Fi b beacons |
| 2 to 9 MSPS | Bluetooth Remote ID only, no DJI drones |
| RTL-SDR, Airspy | Nothing without a downconverter; they end near 1.8 GHz |

## Install

1. Close SDR#.
2. Copy `plugin/SDRSharp.DroneId` into the `Plugins` folder next to `SDRSharp.dotnet9.exe`.
3. If Windows blocks the DLL, right-click it, choose Properties, then Unblock.
4. Start SDR# and open **Plugins > Decoders: Drone ID**.

## Try it without a radio

1. Unzip `test-recording/simulated-drones-2402MHz.zip`.
2. In SDR#, choose the source that plays IQ recordings and open the WAV file.
3. In the plugin, choose **Bluetooth 37 only (2402 MHz)** and press **Listen**.
4. Start the radio. Three simulated drones appear over the Bonneville Salt Flats in Utah.

## Use it

1. Set the radio's sample rate to 20 MSPS and start it.
2. Choose **Scan 2.4 GHz** and press **Listen**. Scanning retunes SDR#, and stops if you tune by hand.
3. The "Frames heard" counters include ordinary Wi-Fi and Bluetooth devices. If they rise, reception works.

## What it receives

- Remote ID over Wi-Fi beacon, Wi-Fi Aware and Bluetooth 4 advertising
- DJI DroneID on OcuSync 2 drones such as the Mini 2 and Mavic Air 2

It does not receive encrypted DJI DroneID, Bluetooth 5 Long Range Remote ID, or drones that send no ID.

## Known limits

- Signal is in dBFS, relative to the radio's full scale. It is not dBm.
- DJI DroneID altitude is approximate. Its units are not published, and published decoders disagree.
- One radio hears one 20 MHz slice at a time, so a full 2.4 GHz scan takes about 16 seconds.
- Unknown DJI models show as "DJI (model code ...)". Add them to `drone-models.csv`.

## Privacy

- Your own location is rounded to about 1 km, kept in memory and drawn only on your screen. It is never saved, logged or shared.
- An IP lookup service (freeipapi.com or ipwho.is) sees your IP address, unless you choose "GPS / Windows location only" or "Off".
- OpenStreetMap sees which map area you view.
- Drone broadcasts also contain the pilot's position. The plugin does not read or show it.

## Build

1. Install the .NET 9 SDK.
2. Copy `SDRSharp.Common.dll`, `SDRSharp.Radio.dll` and `SDRSharp.PanView.dll` from the `lib` folder of the [SDR# plugin SDK](https://airspy.com/download/) into `src/lib`.
3. In `src`, run `dotnet build -c Release`.

## Credits

- Map data © OpenStreetMap contributors
- DJI waveform facts: [Drone Security and the Mysterious Case of DJI's DroneID](https://www.ndss-symposium.org/wp-content/uploads/2023-217-paper.pdf) (NDSS 2023) and [proto17/dji_droneid](https://github.com/proto17/dji_droneid). No code from either is included.

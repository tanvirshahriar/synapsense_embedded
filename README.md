# SynapSense

Wrist-worn seizure detection on the Seeed XIAO nRF52840 Sense. It detects sustained rhythmic shaking from the IMU and alerts a phone over BLE.

**Build:** open in PlatformIO and upload (board: `seeed-xiao-mbed-nrf52840-sense`).

**Phone:** in nRF Connect, connect to `SynapSense` and enable notifications on service `62EF0000-…`:
`0001` alert, `0002` status, `0003` battery.

**Simulation:** see `sim/` (results in `sim/results.txt`).

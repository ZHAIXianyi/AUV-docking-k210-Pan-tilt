# K210 Pan–Tilt Tracking for AUV Docking

`k210_v6Air.py` is a CanMV MicroPython script for tracking a hexagonal array of six green docking lamps. It uses colour segmentation and geometric matching to acquire the array. After six-lamp lock, it can continue estimating the array centre from five matched lamps if one lamp is switched off.

## Running the script

Open `k210_v6Air.py` in CanMV IDE and run it on the K210. For pan–tilt operation, use the matching STM32 controller firmware and a serial link configured at 9600 bit/s. Insert an SD card for recording.

| BOOT button | Action |
|---|---|
| Short press | Start or stop recording JPEG frames and timestamped CSV logs. |
| Long press | Switch between the underwater and air range modes. The script starts in underwater mode. |

The underwater range readout applies an empirical scale factor of 1.30 for the camera and housing used in the tank tests.

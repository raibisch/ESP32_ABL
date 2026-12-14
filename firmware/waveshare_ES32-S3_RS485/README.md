# Waveshare ESP32-S3-RS485-CAN (8 MB & 16 MB Flash)

The `partitions_abl.bin` in this folder uses an 8 MB flash layout (`0x000000` – `0x800000`) and is compatible with **both 8 MB and 16 MB Flash** variants of the Waveshare ESP32-S3-RS485-CAN:

* `0x0000` – `bootloader.bin`
* `0x8000` – `partitions_abl.bin` (8 MB / 16 MB compatible)
* `0x10000` – `firmware.bin`
* `0x670000` – `spiffs.bin`


It can be flash with firmware.bin and spiffs.bin by using esptool:
esptool --chip esp32s3 --port /dev/ttyACM0 --baud 921600 write-flash -z   0x8000 partitions_abl.bin   0x10000 firmware.bin   0x670000 spiffs.bin
Replace ttyACM0 with the one registred from kernel.

# Door lights firmware

Firmware for two ESP32 boards driving BTF-LIGHTING 24V WS2811 dual-IC strips around a door.
Every push to `main` builds `firmware.bin` and publishes it as the latest release; the boards
check every 5 minutes and update themselves. Wi-Fi details and each board's role are stored
on the boards, not in this repository.

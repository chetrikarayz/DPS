# Chetrika Rayz phase swapper (DPS) firmware

ESP32 + SIMCom A7677S + PZEM-004T. Moves a single-phase load between R, Y and B with three
contactors and talks to the Chetrika Rayz backend over 4G.

**Hardware this build is for:** relays **active HIGH** on GPIO 18 (R), 17 (Y), 16 (B);
feedback active LOW on 36/39/34; PZEM RX 27 / TX 26; modem RX 33 / TX 32 at 921600 baud.
All pins are in `firmware.h`. Do **not** flash firmware from the `dps-firmware` repository on
this board: it drives relays active LOW on different pins, so it would close every contactor.

## Build

Arduino IDE or arduino-cli, board **ESP32 Dev Module**, default partition table.
The sketch folder must be named `swapper-SUMIT` (same as the `.ino`).

Tested to compile with ESP32 Arduino core **2.0.17** and **4.0.0**, ArduinoJson **7.4.3**,
PZEM004Tv30 **1.2.1**.

```bash
arduino-cli compile -b esp32:esp32:esp32 swapper-SUMIT
```

Raise `FW_VERSION` in `firmware.h` before every OTA upload. Upload builds as hardware type
**DPS** in the admin portal.

Per-build options (`--build-property "compiler.cpp.extra_flags=-D..."`):

| Define | Default | |
|---|---|---|
| `DEVICE_API_KEY` | `cms-device-key-default` | Set a real key before field use |
| `API_SERVER` | `https://api.chetrikarayz.in` | |
| `GSM_SSL_VERSION` | `4` | `3` pins TLS 1.2 |
| `GSM_CA_CERT_FILE` | unset | Verify the server certificate with a CA stored on the modem |
| `TELEMETRY_INTERVAL_MS` | `10000` | |
| `COMMAND_POLL_INTERVAL_MS` | `3000` | |

## Safety behaviour

- Relays are forced OFF as the very first thing at boot.
- Swaps are break-before-make: all off, wait the switch delay (500–30000 ms), confirm every
  contactor released, close one, confirm its feedback. Feedback is read 3 times per check.
- A contactor that closes without being commanded for 1 s opens **all** relays and latches a
  fault. A commanded contactor that drops out is latched as a fault and reported.
- These checks keep running while the modem is busy (bring-up, HTTP, OTA).
- A fault blocks OTA and server-driven phase changes. Clear it with the `clear_fault` command
  or `CLEAR` on the serial console; it clears only when feedback is healthy.
- The last phase is restored at boot. It is always the phase the relays really reached, so a
  failed switch is not re-closed. After 3 crash-type reboots in a row (brownout, panic,
  watchdog) within 5 minutes each, the phase is **not** restored until an operator sends a swap.
- A task watchdog reboots the board if the loop hangs for 120 s.

## Network behaviour

- One request per loop pass: telemetry every 10 s (and right after a swap), command poll every
  3 s, heartbeat every 60 s, update check every hour.
- A 4xx/5xx reply means the server is reachable; the modem is restarted only after 3 requests
  in a row get no HTTP answer. Repeated bring-up failures and 20 minutes without a server
  answer trigger a modem soft reset (`AT+CFUN=1,1`); the ESP32 and relays are not reset.

## OTA

- MD5 is required; the image must contain this board's marker `CRZ-FW-DEVICE:DPS-AH1;`.
- A new image that does not reach the server within 30 minutes of its first boot is rolled
  back by the bootloader.
- An image identical to the last one installed over the air is not installed again.
- Units still on 1.2.0 have none of these checks; update them over USB or with care.

## Serial console (115200 baud)

`R`, `Y`, `B`, `OFF`, `SWAP <R|Y|B>`, `STATUS`, `DATA`, `GSM`, `APN <apn>`, `DELAY <ms>`,
`CLEAR`, `RESTART`, `HELP`.

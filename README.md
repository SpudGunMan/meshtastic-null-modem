# Meshtastic Null-Modem Bridge

Run DOS-era serial software over a Meshtastic LoRa network.

This project turns a Linux virtual serial port into a low-speed, buffered link between a DOS emulator and Meshtastic. It is useful for experiments that need more than a text chat: legacy terminal programs, serial protocols, bulletin-board software, and unattended equipment can exchange data through an off-grid mesh instead of being tied to Wi-Fi or cellular coverage.

## Why this project is worth your time

- **Makes old serial software useful again.** DOSBox/DOSBox-X or QEMU programs can use a normal COM port while data travels over Meshtastic.
- **Imitates a real null-modem connection.** `tty0tty` exposes linked virtual serial devices, including RTS/CTS flow-control behavior that basic PTYs do not provide.
- **Protects slow links from buffer overruns.** The bridge chunks data into LoRa-sized packets, queues inbound and outbound traffic, pauses transmission at configurable watermarks, and reports drops and backlog.
- **Supports reliable or lower-latency modes.** ACK-paced transmission retries stalled delivery by timeout; ACKless mode trades confirmation for a steadier stream and configurable packet pacing.
- **Works with radios directly or through meshtasticd.** Connect over USB serial or to a local/remote Meshtastic TCP API.

## How it works

`meshTTY2.py` bridges `/dev/tnt0` to Meshtastic. Configure your DOS emulator for `/dev/tnt1`, the opposite end of the virtual null-modem pair.

```text
DOS emulator
  -> /dev/tnt1 <---- tty0tty ----> /dev/tnt0
                                      |
                                      | meshTTY2.py
                                      v
                              Meshtastic radio
                                      |
                               LoRa mesh network
```

## Requirements

- Linux with `tty0tty`
- A Meshtastic radio or a reachable `meshtasticd` instance
- Python 3
- A DOS emulator or serial application

## ESP32 and TTL voltage levels

Most ESP32 boards use 3.3 V TTL (often described as 3 V TTL) for UART logic. Use a TTL converter or level shifter that supports 3.3 V on the ESP32 side, and never connect ESP32 UART pins directly to 5 V logic or a 5 V TTL converter unless the converter is specifically designed to tolerate 3.3 V devices.

## Quick start

Install and load `tty0tty`:

```bash
git clone https://github.com/freemed/tty0tty.git
cd tty0tty/module
make
sudo make install
sudo modprobe tty0tty
sudo chmod 666 /dev/tnt*
```

Install the Python dependencies:

```bash
python3 -m pip install pyserial meshtastic
```

Start the bridge with an attached radio:

```bash
python3 meshTTY2.py --transport serial --radio-port /dev/ttyUSB0
```

Using `meshtasticd`'s native PTY in serial mode:

```bash
python3 meshTTY2.py --transport serial --radio-port "/tmp/meshserial"
```

Ensure the `meshtasticd` config YAML includes:

```yaml
display:
  displaymode: TWOCOLOR
```

Use TCP mode instead:

```bash
python3 meshTTY2.py --transport tcp --host 127.0.0.1
```

Point the DOS or Linux serial application at `/dev/tnt1`.

## Meshtastic serial channel

The selected Meshtastic channel must have the Serial module enabled. One common configuration is:

```bash
meshtastic --port /dev/ttyUSB0 --ch-add serial
meshtastic --port /dev/ttyUSB0 --set serial.enabled true
meshtastic --port /dev/ttyUSB0 --set serial.mode SIMPLE
```

## Useful options

```bash
# Send to a specific node instead of broadcasting
python3 meshTTY2.py --destination '!a1b2c3d4'

# Match the emulator's COM-port baud rate
python3 meshTTY2.py --baud-rate 9600

# Disable ACK pacing
python3 meshTTY2.py --no-ack --packet-interval 0.2

# Adjust packet and buffer behavior
python3 meshTTY2.py --chunk-size 200 --ack-timeout 2.0 \
  --high-water 200 --low-water 64 --max-tx-buffer 8192
```

Run `python3 meshTTY2.py --help` for every option.

## Emulator setup

DOSBox/DOSBox-X uses a direct serial port such as:

```ini
[serial]
serial1=directserial realport:tnt1 rxdelay:5
```

For QEMU:

```bash
-chardev serial,id=com1,path=/dev/tnt1
-device isa-serial,chardev=com1
```

## Limitations

- A LoRa mesh is slow and lossy; this is not a substitute for Ethernet or reliable full-speed RS-232.
- Meshtastic channel configuration and radio coverage determine end-to-end behavior.
- ACK pacing depends on Meshtastic routing ACKs and is tuned with `--ack-timeout`.
- Software that ignores RTS/CTS may continue sending past the configured buffer; slower baud rates and longer packet spacing can help.

## License

GNU Affero General Public License v3.0. See [LICENSE](LICENSE).

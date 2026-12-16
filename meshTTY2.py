#!/usr/bin/env python3
"""
meshTTY2.py - ACK-Paced RTS/CTS Bridge for Meshtastic + DOS

Bridges a tty0tty virtual null-modem port (/dev/tnt0) to a Meshtastic radio over
USB serial or to meshtasticd over TCP. The DOS emulator uses the opposite end
(/dev/tnt1). Output is chunked for LoRa, optionally ACK-paced, and protected by
RTS/CTS flow control plus configurable buffer watermarks.

===============================================================================
1. INSTALL & LOAD TTY0TTY
===============================================================================
Standard Linux PTYs do not emulate physical RTS/CTS lines. tty0tty creates
linked pairs (/dev/tnt0 <-> /dev/tnt1), allowing this bridge to drop RTS on
tnt0 and make CTS fall at the DOS emulator's emulated 16550 UART.

  git clone https://github.com/freemed/tty0tty.git
  cd tty0tty/module
  make
  sudo make install
  sudo modprobe tty0tty
  sudo chmod 666 /dev/tnt*

To load tty0tty at boot:

  echo tty0tty | sudo tee /etc/modules-load.d/tty0tty.conf

For persistent permissions, create /etc/udev/rules.d/99-tty0tty.rules:

  KERNEL=="tnt[0-9]*", MODE="0666"

===============================================================================
2. PREPARE THE MESHTASTIC CONNECTION
===============================================================================
Install the Python dependencies:

  pip install pyserial meshtastic

USB serial mode (default) connects directly to the locally attached radio:

  python3 meshTTY2.py --transport serial --radio-port /dev/ttyUSB0

Use /dev/ttyACM0 if the radio appears there. Confirm the device with:

  ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null

TCP mode connects to a local or remote meshtasticd:

  python3 meshTTY2.py --transport tcp --host 127.0.0.1

The configured Meshtastic channel must have the Serial module enabled. Example
commands for the channel containing this bridge:

  meshtastic --port /dev/ttyUSB0 --ch-add serial
  meshtastic --port /dev/ttyUSB0 --set serial.enabled true
  meshtastic --port /dev/ttyUSB0 --set serial.mode SIMPLE

===============================================================================
3. RUN THE BRIDGE
===============================================================================
ACK pacing is enabled by default with a 2-second timeout:

  python3 meshTTY2.py

ACKless mode avoids waiting for delivery confirmation and spaces packets by
0.2 seconds to avoid flooding the Meshtastic queue:

  python3 meshTTY2.py --no-ack
  python3 meshTTY2.py --no-ack --packet-interval 0.1

Common overrides:

  --bridge-port /dev/tnt0
  --destination '!a1b2c3d4'
  --channel 1
  --baud-rate 9600
  --chunk-size 200
  --ack-timeout 2.0

Run 'python3 meshTTY2.py --help' for all command-line options.

===============================================================================
4. CONFIGURE THE DOS EMULATOR
===============================================================================
Point the emulator at the other end of the null-modem pair: /dev/tnt1.

DOSBox / DOSBox-X (dosbox.conf):

  [serial]
  serial1=directserial realport:tnt1

QEMU:

  -chardev serial,id=com1,path=/dev/tnt1
  -device isa-serial,chardev=com1

===============================================================================
5. TUNING & TROUBLESHOOTING
===============================================================================
  * ShortFast / Short Turbo: packet pacing around 0.2-0.3 seconds.
  * Use --no-ack for lower-latency traffic where occasional loss is acceptable.
  * If DOS software ignores CTS, try 1200 or 2400 bps and longer pacing.
  * Confirm the DOS baud rate matches --baud-rate (9600 by default).
"""

import argparse
import os
import select
import sys
import threading
import time

try:
    import serial
    from meshtastic import serial_interface, tcp_interface
    from meshtastic.protobuf import portnums_pb2
    from pubsub import pub
except ImportError:
    print("Install dependencies: pip install pyserial meshtastic")
    sys.exit(1)

# --- Configuration ---
TRANSPORT = os.environ.get("MESHTASTIC_TRANSPORT", "serial")
RADIO_PORT = os.environ.get("MESHTASTIC_RADIO_PORT", "/dev/ttyUSB0")
BRIDGE_PORT = "/dev/tnt0"        # Emulator connects to /dev/tnt1
MESHTASTIC_HOST = "127.0.0.1"    # Local meshtasticd TCP API when using TCP
DEST_NODE = "^all"               # Or set to Node A's specific ID, e.g., "!a1b2c3d4"
CHANNEL_INDEX = 1                # Index of your 'serial' channel (check 'meshtastic --info')

BAUD_RATE = 9600
CHUNK_SIZE = 200                 # Max bytes per LoRa packet (limit is 233)
RX_CHUNK_SIZE = 16               # Match the 16550's 16-byte receive FIFO
ACK_TIMEOUT = 2.0                # Max seconds to wait for Node A ACK before advancing
PACKET_INTERVAL = 0.2            # Minimum delay between packets in ACKless mode
HIGH_WATER = 200                 # Pause DOS (drop RTS) above this backlog
LOW_WATER = 64                   # Resume DOS (raise RTS) below this backlog
MAX_TX_BUFFER = 8192             # Maximum queued bytes; stop reading DOS UART above this
MAX_LORA_PAYLOAD = 233           # Meshtastic LoRa payload limit


class AckPacedBridge:
    def __init__(self, args):
        self.args = args
        self.tx_buffer = bytearray()
        self.rx_buffer = bytearray()
        self.lock = threading.Lock()
        self.ack_event = threading.Event()
        self.ack_event.set()     # Ready to send initially
        self.in_flight = False
        self.in_flight_chunk = None
        self.in_flight_id = None
        self.paused = False
        self.tx_count = 0
        self.rx_count = 0
        self.last_rtt = 0.0
        self.send_time = 0.0
        self.next_send_time = 0.0
        self.next_send_attempt = 0.0
        self.dropped_rx_count = 0

        try:
            self.ser = serial.Serial(
                args.bridge_port,
                baudrate=args.baud_rate,
                rtscts=False,
                dsrdtr=False,
                timeout=0,
            )
            self.set_cts(True)
        except (serial.SerialException, OSError) as exc:
            hint = ""
            if "/dev/tnt" in args.bridge_port:
                hint = (
                    "\nIf /dev/tnt* is missing, load tty0tty and grant access with:\n"
                    "  sudo modprobe tty0tty\n"
                    "  sudo chmod 666 /dev/tnt*\n"
                    "Then verify: ls -l /dev/tnt*"
                )
            raise RuntimeError(
                f"cannot open bridge serial port {args.bridge_port}: {exc}{hint}"
            ) from exc

        try:
            if args.transport == "serial":
                print(f"Connecting to Meshtastic radio on {args.radio_port}...")
                self.iface = serial_interface.SerialInterface(devPath=args.radio_port)
                self.connection_description = args.radio_port
            else:
                print(f"Connecting to meshtasticd at {args.host}...")
                self.iface = tcp_interface.TCPInterface(hostname=args.host)
                self.connection_description = f"meshtasticd at {args.host}"
        except Exception as exc:
            self.ser.close()
            target = args.radio_port if args.transport == "serial" else f"{args.host}"
            raise RuntimeError(
                f"cannot connect Meshtastic {args.transport} interface {target}: {exc}"
            ) from exc

        pub.subscribe(self.on_receive, "meshtastic.receive")

    def on_receive(self, packet, interface):
        decoded = packet.get("decoded", {})
        port = decoded.get("portnum")

        # 1. Incoming raw serial data from Node A -> forward to DOS
        if port == "SERIAL_APP":
            payload = decoded.get("payload", b"")
            if payload:
                with self.lock:
                    if len(self.rx_buffer) + len(payload) <= self.args.max_rx_buffer:
                        self.rx_buffer.extend(payload)
                        self.rx_count += 1
                    else:
                        capacity = max(0, self.args.max_rx_buffer - len(self.rx_buffer))
                        if capacity:
                            self.rx_buffer.extend(payload[:capacity])
                        self.dropped_rx_count += len(payload) - capacity

        # 2. Routing ACK returned from Node A -> release next packet
        elif port == "ROUTING_APP":
            req_id = decoded.get("requestId")
            routing = decoded.get("routing", {})
            err = routing.get("errorReason", "NONE") if isinstance(routing, dict) else "NONE"
            no_error = err in ("NONE", 0, None)
            id_matches = self.in_flight_id is None or req_id == self.in_flight_id
            if self.in_flight and no_error and id_matches:
                self.last_rtt = time.monotonic() - self.send_time
                self.in_flight = False
                self.in_flight_chunk = None
                self.in_flight_id = None
                with self.lock:
                    self.update_flow_control()
                self.ack_event.set()

    def set_cts(self, allow_dos_tx: bool):
        # Re-assert DTR so tty0tty keeps DCD/DSR stable while RTS changes.
        self.ser.dtr = True
        self.ser.rts = allow_dos_tx
        self.paused = not allow_dos_tx

    def update_flow_control(self):
        buf_len = len(self.tx_buffer)
        if buf_len >= self.args.high_water and not self.paused:
            self.set_cts(False)
        elif buf_len <= self.args.low_water and self.paused and not self.in_flight:
            self.set_cts(True)

    def print_status(self):
        cts_state = "PAUSED (CTS LOW)" if self.paused else "OPEN   (CTS HIGH)"
        if not self.args.use_ack:
            flight_str = "ACKLESS"
        elif self.args.destination == "^all":
            flight_str = "BROADCAST"
        elif self.in_flight:
            flight_str = "WAITING ACK"
        else:
            flight_str = f"RTT {self.last_rtt:.2f}s"
        sys.stdout.write(
            f"\r[BAUD:{self.args.baud_rate} | "
            f"TXbuf:{len(self.tx_buffer):4d}B | RXbuf:{len(self.rx_buffer):4d}B | "
            f"{cts_state} | "
            f"TX: {self.tx_count} | RX: {self.rx_count} | "
            f"drop: {self.dropped_rx_count} | InFlight:{flight_str}]   "
        )
        sys.stdout.flush()

    def run(self):
        print(
            f"Bridge active: {self.args.bridge_port} <-> "
            f"{self.connection_description} (Channel {self.args.channel}, "
            f"dest {self.args.destination}, "
            f"{'ACK paced' if self.args.use_ack else 'ACKless'})"
        )
        print("Point DOS emulator to /dev/tnt1. Press Ctrl+C to stop.\n")

        last_status = time.monotonic()
        try:
            while True:
                # Flush radio RX immediately; otherwise a half-duplex DOS peer
                # can wait for bytes that are sitting only in rx_buffer.
                with self.lock:
                    rx_chunk = bytes(self.rx_buffer[:RX_CHUNK_SIZE])
                if rx_chunk:
                    try:
                        written = self.ser.write(rx_chunk)
                        if written:
                            with self.lock:
                                del self.rx_buffer[:written]
                    except serial.SerialTimeoutException:
                        pass
                    except serial.SerialException as exc:
                        print(f"\nDOS RX write failed: {exc}", file=sys.stderr)

                readable, _, _ = select.select([self.ser.fd], [], [], 0.01)

                # Read from DOS UART
                if self.ser.fd in readable:
                    with self.lock:
                        remaining = max(0, self.args.max_tx_buffer - len(self.tx_buffer))
                    if remaining > 0:
                        data = self.ser.read(min(512, remaining))
                        if data:
                            with self.lock:
                                capacity = max(0, self.args.max_tx_buffer - len(self.tx_buffer))
                                if len(data) > capacity:
                                    data = data[:capacity]
                                self.tx_buffer.extend(data)
                                self.update_flow_control()

                # Check if previous packet timed out waiting for ACK
                now = time.monotonic()
                effective_ack = self.args.use_ack and self.args.destination != "^all"
                if self.in_flight and now - self.send_time > self.args.ack_timeout:
                    with self.lock:
                        self.in_flight = False
                        self.in_flight_chunk = None
                        self.in_flight_id = None
                        self.update_flow_control()
                    self.next_send_attempt = now + self.args.packet_interval
                    self.ack_event.set()

                # ACK mode waits for a reply; ACKless mode sends at a controlled interval.
                ready = (
                    self.ack_event.is_set()
                    if effective_ack
                    else now >= self.next_send_time
                )
                if ready and now >= self.next_send_attempt:
                    with self.lock:
                        chunk = (
                            bytes(self.tx_buffer[:self.args.chunk_size])
                            if self.tx_buffer
                            else None
                        )

                    if chunk:
                        self.send_time = time.monotonic()
                        if effective_ack:
                            with self.lock:
                                self.in_flight = True
                                self.in_flight_chunk = chunk
                                self.in_flight_id = None
                                self.ack_event.clear()

                        try:
                            sent_pkt = self.iface.sendData(
                                chunk,
                                destinationId=self.args.destination,
                                portNum=portnums_pb2.PortNum.SERIAL_APP,
                                channelIndex=self.args.channel,
                                wantAck=effective_ack,
                            )
                            if effective_ack:
                                if isinstance(sent_pkt, dict):
                                    sent_id = sent_pkt.get("id")
                                else:
                                    sent_id = getattr(sent_pkt, "id", None)
                                with self.lock:
                                    self.in_flight_id = sent_id
                            with self.lock:
                                if len(self.tx_buffer) >= len(chunk):
                                    del self.tx_buffer[:len(chunk)]
                                self.update_flow_control()
                            self.tx_count += 1
                            if not effective_ack:
                                self.next_send_time = time.monotonic() + self.args.packet_interval
                        except Exception as exc:
                            print(f"\nSend failed: {exc}", file=sys.stderr)
                            with self.lock:
                                if effective_ack:
                                    self.in_flight = False
                                    self.in_flight_chunk = None
                                    self.in_flight_id = None
                                    self.ack_event.set()
                                    self.update_flow_control()
                                else:
                                    self.next_send_time = time.monotonic() + max(
                                        1.0, self.args.packet_interval
                                    )

                if now - last_status >= 0.2:
                    self.print_status()
                    last_status = now

        except KeyboardInterrupt:
            print("\nShutting down bridge...")
        finally:
            pub.unsubscribe(self.on_receive, "meshtastic.receive")
            self.iface.close()
            self.ser.close()


def parse_args():
    parser = argparse.ArgumentParser(
        description="Bridge a local DOS serial port to Meshtastic over USB serial or TCP."
    )
    parser.add_argument(
        "--transport",
        choices=("serial", "tcp"),
        default=TRANSPORT,
        help="Meshtastic connection type (default: %(default)s)",
    )
    parser.add_argument(
        "--radio-port",
        default=RADIO_PORT,
        help="Meshtastic USB serial device (default: %(default)s)",
    )
    parser.add_argument(
        "--host",
        default=MESHTASTIC_HOST,
        help="meshtasticd host for TCP mode (default: %(default)s)",
    )
    parser.add_argument(
        "--bridge-port",
        default=BRIDGE_PORT,
        help="local virtual serial device (default: %(default)s)",
    )
    parser.add_argument(
        "--destination",
        default=DEST_NODE,
        help="Meshtastic destination node (default: %(default)s)",
    )
    parser.add_argument(
        "--channel",
        type=int,
        default=CHANNEL_INDEX,
        help="Meshtastic channel index (default: %(default)s)",
    )
    parser.add_argument(
        "--baud-rate",
        type=int,
        default=BAUD_RATE,
        help="local virtual UART baud rate (default: %(default)s)",
    )
    parser.add_argument(
        "--chunk-size",
        type=int,
        default=CHUNK_SIZE,
        help="bytes per LoRa packet (default: %(default)s)",
    )
    parser.add_argument(
        "--ack-timeout",
        type=float,
        default=ACK_TIMEOUT,
        help="seconds to wait for an ACK (default: %(default)s)",
    )
    parser.set_defaults(use_ack=True)
    parser.add_argument(
        "--no-ack",
        action="store_false",
        dest="use_ack",
        help="send without waiting for LoRa ACKs",
    )
    parser.add_argument(
        "--packet-interval",
        type=float,
        default=PACKET_INTERVAL,
        help="minimum seconds between ACKless packets (default: %(default)s)",
    )
    parser.add_argument(
        "--max-tx-buffer",
        type=int,
        default=MAX_TX_BUFFER,
        help="maximum queued DOS-to-radio bytes (default: %(default)s)",
    )
    parser.add_argument(
        "--max-rx-buffer",
        type=int,
        default=MAX_TX_BUFFER,
        help="maximum queued radio-to-DOS bytes (default: %(default)s)",
    )
    parser.add_argument(
        "--high-water",
        type=int,
        default=HIGH_WATER,
        help="pause DOS RTS at this transmit backlog (default: %(default)s)",
    )
    parser.add_argument(
        "--low-water",
        type=int,
        default=LOW_WATER,
        help="resume DOS RTS at this transmit backlog (default: %(default)s)",
    )
    if len(sys.argv) == 1:
        parser.print_help()
        raise SystemExit(0)

    args = parser.parse_args()

    if not 1 <= args.chunk_size <= MAX_LORA_PAYLOAD:
        parser.error(f"--chunk-size must be between 1 and {MAX_LORA_PAYLOAD}")
    if args.ack_timeout <= 0:
        parser.error("--ack-timeout must be greater than zero")
    if args.packet_interval < 0:
        parser.error("--packet-interval cannot be negative")
    if args.baud_rate <= 0:
        parser.error("--baud-rate must be greater than zero")
    if args.channel < 0:
        parser.error("--channel cannot be negative")
    if args.max_tx_buffer <= 0:
        parser.error("--max-tx-buffer must be greater than zero")
    if args.max_rx_buffer <= 0:
        parser.error("--max-rx-buffer must be greater than zero")
    if not 0 <= args.low_water <= args.high_water <= args.max_tx_buffer:
        parser.error(
            "--low-water and --high-water must satisfy "
            "0 <= low <= high <= --max-tx-buffer"
        )

    return args


if __name__ == "__main__":
    try:
        arguments = parse_args()
        bridge = AckPacedBridge(arguments)
        bridge.run()
    except RuntimeError as exc:
        print(f"\nStartup failed: {exc}", file=sys.stderr)
        raise SystemExit(1)
    except (serial.SerialException, OSError) as exc:
        print(f"\nSerial error: {exc}", file=sys.stderr)
        raise SystemExit(1)

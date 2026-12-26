#!/bin/bash
# Compile a sketch on this laptop and upload it to the ESP32-C6 plugged into the Pi.
#   ./flash_via_pi.sh led_test/led_test      LED test
#   ./flash_via_pi.sh wall_e_crawler_usb     driving
# Stop whatever uses the ESP32 on the Pi first. PI=<address> overrides the Pi's address.
set -euo pipefail
PI=wall-e@${PI:-192.168.1.21}
SSH=(-o BatchMode=yes -o ConnectTimeout=8 -o HostKeyAlias=192.168.0.106)
CLI=${ARDUINO_CLI:-$HOME/Downloads/arduino-ide_2.3.11_Linux_64bit/resources/app/lib/backend/resources/arduino-cli}
ESPTOOL=$(ls "$HOME"/.arduino15/packages/esp32/tools/esptool_py/*/esptool | tail -1)
build=$(mktemp -d); trap 'rm -rf "$build"' EXIT
name=$(basename "$1")
"$CLI" compile -b esp32:esp32:esp32c6 --build-path "$build" "$1" | grep "Sketch uses"

# Serves the Pi's USB port on its loopback only; ssh carries it to this laptop.
ssh "${SSH[@]}" "$PI" 'cat > /tmp/esp_port.py' <<'E'
import socket, threading, time
import serial, serial.rfc2217
s = serial.Serial(None, 115200, timeout=0.05, exclusive=True)
s.dtr = s.rts = False
s.port = "/dev/ttyACM0"
s.open()
l = socket.socket()
l.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
l.bind(("127.0.0.1", 4000))
l.listen(1)
c, _ = l.accept()
c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
class Out:
    write = staticmethod(c.sendall)
port = serial.rfc2217.PortManager(s, Out())
def to_laptop():
    while True:
        try:
            data = s.read(s.in_waiting or 1)
        except Exception:  # the ESP32 leaves USB for a moment when it resets
            time.sleep(0.2)
            try:
                s.close()
                s.open()
            except Exception:
                pass
            continue
        if data:
            c.sendall(b"".join(port.escape(data)))
threading.Thread(target=to_laptop, daemon=True).start()
while data := c.recv(4096):
    try:
        s.write(b"".join(port.filter(data)))
    except Exception as e:
        print(e, flush=True)
E
ssh "${SSH[@]}" -o ExitOnForwardFailure=yes -L 14000:127.0.0.1:4000 "$PI" 'timeout 120 python3 /tmp/esp_port.py; rm -f /tmp/esp_port.py' &
sleep 4
"$ESPTOOL" --chip esp32c6 --port rfc2217://127.0.0.1:14000 --before usb-reset --after hard-reset write-flash \
  0x0 "$build/$name.ino.bootloader.bin" 0x8000 "$build/$name.ino.partitions.bin" \
  0xe000 "$build/boot_app0.bin" 0x10000 "$build/$name.ino.bin" | grep -E "Wrote|verified|resetting|rror"
wait || true
echo "Uploaded $name"

import socket, base64, serial, time, os, pty, tty
USER, PW = "pigavQHt", "yGedy9Pt"
LINK = os.path.expanduser("~/gps_rtk")
import glob
# Find the GPS by its USB name (CH340 chip, "1a86"), not by ttyUSB number:
# the number depends on plug-in order and another USB-serial device (CP2102) is also on the car.
# Override with:  export GPS_PORT=/dev/ttyUSBx
GPS_PORT = (os.environ.get("GPS_PORT")
            or next(iter(sorted(glob.glob("/dev/serial/by-id/usb-1a86_*"))), None)
            or "/dev/ttyUSB0")
print("GPS receiver port:", GPS_PORT, "" if "1a86" in GPS_PORT or os.environ.get("GPS_PORT")
      else "  <-- WARNING: GPS (CH340) not found by name, guessing ttyUSB0")
ser = serial.Serial(GPS_PORT, 115200, timeout=0.05)
master, slave = pty.openpty(); tty.setraw(slave); os.set_blocking(master, False)
if os.path.lexists(LINK): os.remove(LINK)
os.symlink(os.ttyname(slave), LINK)
print("DonkeyCar GPS port:", LINK)
def connect():
    while True:
        try:
            s = socket.create_connection(("polaris.pointonenav.com", 2101), timeout=10)
            auth = base64.b64encode(f"{USER}:{PW}".encode()).decode()
            s.sendall(f"GET /POLARIS HTTP/1.0\r\nUser-Agent: NTRIP rtk_bridge\r\nAuthorization: Basic {auth}\r\n\r\n".encode())
            hdr = s.recv(100)
            if b"200" in hdr:
                s.settimeout(0.02); print("Polaris connected"); return s
            print("Polaris refused:", hdr[:40])
        except Exception as e:
            print("Polaris connect failed:", e)
        time.sleep(5)
s = connect()
buf, last_gga, tg, tp = b"", None, 0, 0
while True:
    data = ser.read(1024)
    if data:
        try: os.write(master, data)
        except OSError: pass
        buf += data
        *lines, buf = buf.split(b"\n")
        for l in lines:
            if b"GGA" in l:
                last_gga = l.strip() + b"\r\n"
                if time.time() - tp > 10:
                    print("fix =", l.split(b",")[6].decode()); tp = time.time()
    try:
        if last_gga and time.time() - tg > 5:
            s.sendall(last_gga); tg = time.time()
        d = s.recv(4096)
        if d: ser.write(d)
        else: raise ConnectionError("closed")
    except socket.timeout:
        pass
    except Exception as e:
        print("Polaris dropped:", e); s.close(); s = connect()

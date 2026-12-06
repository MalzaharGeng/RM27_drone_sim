"""SITL-only loopback GCS. The only outbound message is a GCS heartbeat."""
import select
import socket
import time

from pymavlink.dialects.v20 import common as mavlink


def main():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 14550))
        sock.connect(("127.0.0.1", 18570))
        sock.setblocking(False)
        rx = mavlink.MAVLink(None)
        rx.robust_parsing = True
        rx_seen = False
        last_rx = 0.
        last_tx = 0.
        class Wire:
            def write(self, frame):
                return sock.send(frame)
        tx = mavlink.MAVLink(Wire(), srcSystem=255, srcComponent=190)
        print("loopback GCS: 127.0.0.1:14550 <-> 127.0.0.1:18570; heartbeat only", flush=True)
        while True:
            readable, _, _ = select.select([sock], [], [], .15)
            if readable:
                for item in rx.parse_buffer(sock.recv(65535)) or ():
                    if (item.get_type() == "HEARTBEAT"
                            and (item.get_srcSystem(), item.get_srcComponent()) == (1, 1)
                            and item.autopilot == mavlink.MAV_AUTOPILOT_PX4):
                        last_rx = time.monotonic()
                        if not rx_seen:
                            print("received PX4 SYSID 1 COMPID 1 heartbeat", flush=True)
                            rx_seen = True
            now = time.monotonic()
            if now-last_rx <= 3. and now-last_tx >= .5:
                tx.heartbeat_send(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3)
                if not last_tx:
                    print("sent first GCS heartbeat", flush=True)
                last_tx = now


if __name__ == "__main__":
    main()

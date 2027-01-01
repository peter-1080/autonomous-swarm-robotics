import socket
from config import ROBOT_IPS, ROBOT_UDP_PORT, LAPTOP_UDP_PORT

class RobotUDP:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", LAPTOP_UDP_PORT))
        self.sock.setblocking(False)

    def command(self, robot_id, linear_mm_s, angular_deg_s):
        packet = f"CMD,{robot_id},{linear_mm_s:.1f},{angular_deg_s:.1f}".encode()
        self.sock.sendto(packet, (ROBOT_IPS[robot_id], ROBOT_UDP_PORT))

    def receive_status(self):
        messages = []
        while True:
            try:
                data, addr = self.sock.recvfrom(256)
            except BlockingIOError:
                break
            parts = data.decode(errors="ignore").strip().split(",")
            if len(parts) >= 5 and parts[0] == "STATUS":
                try:
                    messages.append({
                        "id": int(parts[1]),
                        "left_ticks": int(parts[2]),
                        "right_ticks": int(parts[3]),
                        "heading_deg": float(parts[4]),
                        "address": addr[0],
                    })
                except ValueError:
                    pass
        return messages

    def close(self):
        self.sock.close()

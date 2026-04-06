#!/usr/bin/env python3
import os
import socket
import struct
import threading
import time


def _resolve_send_addr():
    host = os.environ.get("LITE3_HOST", "192.168.1.120")
    port = int(os.environ.get("LITE3_PORT", "43893"))
    return host, port


class HeartBeat:
    def __init__(self):
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.send_addr = _resolve_send_addr()
        self.heart_task = threading.Thread(target=self.send_heartbeat, daemon=True)
        self.heart_task.start()

    def send_heartbeat(self):
        while True:
            data = struct.pack("<3i", 0x21040001, 0, 0)
            self.udp_socket.sendto(data, self.send_addr)
            time.sleep(0.5)


class ControlRobot:
    def __init__(self):
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.send_addr = _resolve_send_addr()

    def send_data(self, code, value, data_type):
        data = struct.pack("<3i", code, value, data_type)
        self.udp_socket.sendto(data, self.send_addr)

    def stand_up(self):
        self.send_data(0x21010202, 0, 0)
        self.send_data(0x21010D06, 0, 0)
        time.sleep(2.0)

    def stop(self):
        self.send_data(0x21020C0E, 20000, 0)
        time.sleep(0.05)

    def turn_to_auto(self):
        self.send_data(0x21010C03, 0, 0)
        time.sleep(0.05)

    def turn_to_manual(self):
        self.send_data(0x21010C02, 0, 0)
        time.sleep(0.05)

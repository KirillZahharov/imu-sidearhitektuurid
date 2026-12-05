"""MQTT vastuvõtumoodul.

Andur avaldab paketid vahendusserverile (Mosquitto), sild tellib teema.
Teenusekvaliteet (QoS 0 või 1) määratakse käivitamisel. Vajab teeki paho-mqtt.
"""

from __future__ import annotations

import queue
import socket
import time
from typing import Iterator

import paho.mqtt.client as mqtt

from bridge.transport import TimestampedPacket, bp


class MqttTransport:
    def __init__(self, host: str, port: int, topic: str, qos: int, *, source: str = "radio") -> None:
        self.host = host
        self.port = port
        self.topic = topic
        self.qos = qos
        self.port_name = f"mqtt:{host}:{port}/{topic}"
        self.baud = None
        self.source = source
        self.extractor = bp.FrameExtractor()  # ühtse liidese jaoks
        self.bad_crc = 0
        self.bad_size = 0
        self._client: mqtt.Client | None = None
        self._queue: "queue.Queue[bytes]" = queue.Queue()

    # paho kutsub need funktsioonid välja oma võrgulõimes.
    def _on_message(self, _client, _userdata, msg) -> None:
        self._queue.put(bytes(msg.payload))

    def _on_connect(self, client, _userdata, _flags, rc, *_a) -> None:
        if rc == 0:
            client.subscribe(self.topic, qos=self.qos)
            print(f"[mqtt] tellitud {self.topic} (QoS {self.qos})")
        else:
            print(f"[mqtt] ühendus {self.host}:{self.port} ebaõnnestus, kood {rc}")

    def _on_socket_open(self, _client, _userdata, sock) -> None:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)  # Nagle'i algoritm välja

    def open(self) -> None:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)  # paho-mqtt 2.x
        client.on_message = self._on_message
        client.on_connect = self._on_connect
        client.on_socket_open = self._on_socket_open
        client.connect(self.host, self.port, keepalive=10)
        client.loop_start()  # paho hoiab ühendust ja ühendub katkemisel uuesti
        self._client = client

    def close(self) -> None:
        if self._client is not None:
            self._client.loop_stop()
            self._client.disconnect()
            self._client = None

    def read_packets(self) -> Iterator[TimestampedPacket]:
        if self._client is None:
            raise RuntimeError("MQTT-klient ei ole avatud")
        while True:
            try:
                payload = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            t_recv = time.time_ns()
            if len(payload) != bp.PACKET_SIZE:
                self.bad_size += 1
                continue
            try:
                pkt = bp.Packet.unpack(payload, verify=True)
            except ValueError:
                self.bad_crc += 1
                continue
            yield TimestampedPacket(pkt=pkt, t_pc_recv_ns=t_recv, source=self.source)

    @property
    def stats(self) -> dict:
        return {"frames_bad_crc": self.bad_crc, "frames_bad_size": self.bad_size}

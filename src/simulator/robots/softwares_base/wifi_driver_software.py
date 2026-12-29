import socket

from simulator.robots.softwares_base.software_config import WifiSoftwareConfig


class WifiDriverSoftware:
    def __init__(self, config: WifiSoftwareConfig) -> None:
        self.config = config

        self.wifi_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.wifi_client: socket.socket | None = None

        self.frame = bytearray()

    def init(self):
        self.wifi_server.bind((self.config.ip, self.config.port))
        self.wifi_server.listen()
        self.wifi_server.setblocking(False)

    def _check_client(self):
        if self.wifi_client is None:
            try:
                self.wifi_client, _ = self.wifi_server.accept()
            except BlockingIOError:
                return  # personne ne se connecte pour l'instant
            self.wifi_client.setblocking(False) # type: ignore | recv() doit lever BlockingIOError quand il n'y a rien

    def close_client(self):
        if self.wifi_client is not None:
            self.wifi_client.close()
            self.wifi_client = None
        self.frame.clear()  # une trame incomplète ne doit pas polluer le client suivant

    @staticmethod
    def _consume_frame(frame: bytearray, count: int) -> bytearray:
        del frame[:count]
        return frame

    def _process_wifi_frames(self, frame: bytearray) -> tuple[int, int, int] | None:
        while len(frame) >= 2:
            if frame[0] != self.config.protocol.sync1 or frame[1] != self.config.protocol.sync2:
                self._consume_frame(frame, 1)
                continue

            if len(frame) < self.config.protocol.frame_size:
                return None

            received_crc = int.from_bytes(frame[10:12], "big")

            # Destinataire incorrect ou CRC invalide : on décale d'un octet et on se réaligne
            if frame[2] != self.config.protocol.device_id or self.crc16(frame[2:10]) != received_crc:
                self._consume_frame(frame, 1)
                continue

            command_x = int.from_bytes(frame[4:6], "big", signed=True)
            command_y = int.from_bytes(frame[6:8], "big", signed=True)
            command_rotation = int.from_bytes(frame[8:10], "big", signed=True)

            self.send_ack(frame[3])

            self._consume_frame(frame, self.config.protocol.frame_size)

            return  command_x, command_y, command_rotation
        return None

    def receive_wifi_data(self) -> tuple[int, int, int] | None:
        self._check_client()
        if self.wifi_client is None:
            return None

        while len(self.frame) < self.config.protocol.frame_size:
            try:
                data = self.wifi_client.recv(1)
            except BlockingIOError:
                break

            if data == b'':
                raise ConnectionError("Client disconnected")

            self.frame.extend(data)

        return self._process_wifi_frames(self.frame)

    @staticmethod
    def crc16(data: bytes | bytearray) -> int:
        # CRC-16/CCITT-FALSE (polynôme 0x1021, valeur initiale 0xFFFF), identique au firmware
        crc = 0xFFFF

        for octet in data:
            crc ^= octet << 8

            for _ in range(8):
                if crc & 0x8000:
                    crc = ((crc << 1) ^ 0x1021) & 0xFFFF
                else:
                    crc = (crc << 1) & 0xFFFF

        return crc

    def send_ack(self, seq: int) -> None:
        # ACK : AA 55 seq CRC(seq), CRC sur le seul octet seq, big-endian
        crc = self.crc16(bytes([seq]))
        frame = bytes([self.config.protocol.sync1, self.config.protocol.sync2, seq, crc >> 8, crc & 0xFF])
        self.wifi_client.sendall(frame) # type: ignore
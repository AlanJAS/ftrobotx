"""
Transportes: puerto serie (USB o Bluetooth) o conexión TCP al simulador.

Todos ofrecen la misma interfaz mínima:
    read(n)  -> bytes   (espera como mucho `timeout` segundos, puede devolver menos)
    write(b)
    reset_input_buffer()
    close()
"""

from __future__ import annotations

import socket
import sys
from typing import List, Optional, Tuple

from .protocol import BAUDRATE, USB_IDS


class TransportError(IOError):
    pass


class SocketTransport:
    """Transporte sobre un socket (simulador en otro proceso o socketpair en pruebas)."""

    def __init__(self, sock: socket.socket, timeout: float = 0.01, name: str = "socket") -> None:
        self._sock = sock
        self._sock.settimeout(timeout)
        self.name = name

    def read(self, n: int = 4096) -> bytes:
        try:
            data = self._sock.recv(max(1, n))
        except socket.timeout:
            return b""
        except OSError as e:
            raise TransportError(str(e)) from e
        if not data:
            raise TransportError("conexión cerrada")
        return data

    def write(self, data: bytes) -> None:
        try:
            self._sock.sendall(data)
        except OSError as e:
            raise TransportError(str(e)) from e

    def reset_input_buffer(self) -> None:
        self._sock.setblocking(False)
        try:
            while self._sock.recv(4096):
                pass
        except (BlockingIOError, OSError):
            pass
        finally:
            self._sock.settimeout(0.01)

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass


class SerialTransport:
    """Puerto COM real (requiere pyserial)."""

    def __init__(self, port: str, timeout: float = 0.01) -> None:
        serial = _import_serial()
        try:
            if "://" in port:
                self._ser = serial.serial_for_url(port, baudrate=BAUDRATE, timeout=timeout,
                                                  write_timeout=2)
            else:
                self._ser = serial.Serial(port, BAUDRATE, timeout=timeout, write_timeout=2)
        except (serial.SerialException, ValueError) as e:
            raise TransportError("no se pudo abrir %s: %s" % (port, e)) from e
        self.name = port

    def read(self, n: int = 4096) -> bytes:
        try:
            waiting = self._ser.in_waiting
            return self._ser.read(min(n, waiting) if waiting else 1)
        except Exception as e:  # serial.SerialException, OSError
            raise TransportError(str(e)) from e

    def write(self, data: bytes) -> None:
        try:
            self._ser.write(data)
        except Exception as e:
            raise TransportError(str(e)) from e

    def reset_input_buffer(self) -> None:
        try:
            self._ser.reset_input_buffer()
        except Exception:
            pass

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:
            pass


def _import_serial():
    try:
        import serial  # type: ignore
        return serial
    except ImportError as e:
        raise TransportError(
            "Falta el módulo pyserial. Instálalo con:  python -m pip install pyserial") from e


def find_tx_ports() -> List[Tuple[str, str]]:
    """Devuelve [(puerto, descripción)] de los ROBO TX conectados por USB."""
    _import_serial()
    from serial.tools import list_ports  # type: ignore
    found = []
    for p in list_ports.comports():
        ids = (p.vid, p.pid)
        desc = (p.description or "") + " " + (p.product or "")
        if ids in USB_IDS or "ROBO TX" in desc.upper():
            found.append((p.device, desc.strip()))
    return found


def port_name(port) -> Optional[str]:
    """Convierte lo que recibe OpenController en un nombre de puerto.

    - None, 0 o "auto": busca el TX por su identificador USB
    - número: COMn en Windows
    - texto: se usa tal cual ("COM5", "/dev/ttyACM0", "tcp://localhost:6543")
    """
    if port is None or port == 0 or (isinstance(port, str) and port.lower() == "auto"):
        return None
    if isinstance(port, int):
        if sys.platform.startswith("win"):
            return "COM%d" % port
        raise TransportError(
            "Un número de COM solo tiene sentido en Windows. Usa el nombre del puerto "
            "(por ejemplo '/dev/ttyACM0') o None para buscar el TX automáticamente.")
    return str(port)


def open_transport(port=None) -> object:
    name = port_name(port)
    if name is None:
        ports = find_tx_ports()
        if not ports:
            raise TransportError(
                "No encontré ningún ROBO TX conectado por USB. Revisa el cable y que esté "
                "encendido, o indica el puerto (por ejemplo COM5 o '/dev/ttyACM0').")
        name = ports[0][0]
    low = name.lower()
    if low.startswith("tcp://"):
        host, _, p = name[6:].rpartition(":")
        try:
            sock = socket.create_connection((host or "localhost", int(p)), timeout=3)
        except OSError as e:
            raise TransportError("no se pudo conectar a %s: %s" % (name, e)) from e
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return SocketTransport(sock, name=name)
    return SerialTransport(name)

"""serial_link.py — il canale con l'ESP32 (righe ASCII su USB-UART).

Protocollo: il PC manda "D <dx> <dy>" (e nient'altro); l'ESP risponde con
echi "E ...", stati "S ..." al cambio e diagnostica "X ..." a 1 Hz.
La lettura e' NON bloccante: readline() con timeout aspettava un '\\n' che
il prompt "head>" non manda mai (misurato: 4 ms spreci a ciclo).
"""

import serial


class EspLink:
    def __init__(self, port: str) -> None:
        # timeout cortissimo: la lettura avviene per raffica, vedi read_lines
        self._ser = serial.Serial(port, 115200, timeout=0.01)
        self._buf = b""
        print(f"seriale aperta su {port} — chiudi con Q nella finestra video")

    def send_error(self, dx: float, dy: float) -> None:
        self._ser.write(f"D {dx:.3f} {dy:.3f}\n".encode())
        self._ser.flush()   # forza l'invio immediato

    def read_lines(self) -> list[str]:
        """Le righe complete arrivate dall'ESP (di solito zero o una)."""
        n = self._ser.in_waiting
        if not n:
            return []
        self._buf += self._ser.read(n)
        *complete, self._buf = self._buf.split(b"\n")
        self._buf = self._buf[-512:]   # un frammento senza newline non cresce
        return [c.decode(errors="ignore").strip() for c in complete]

    def close(self) -> None:
        self._ser.close()

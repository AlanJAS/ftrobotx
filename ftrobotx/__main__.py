"""
Diagnóstico rápido:  ftrobotx [puerto] [--watch SEGUNDOS] [--log] [--trace]
(o también: python -m ftrobotx ...)

Busca el ROBO TX, muestra su nombre y firmware, las extensiones conectadas y,
con --watch, el estado de las entradas I1..I8 (como pulsadores) y los contadores.
"""

import argparse
import logging
import sys
import time

from . import protocol as P
from .controller import TXController, TXError
from .transport import TransportError, find_tx_ports


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="ftrobotx", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default=None,
                    help="COM5, /dev/ttyACM0, tcp://localhost:6543 (por defecto: buscar por USB)")
    ap.add_argument("--watch", type=float, default=0, help="mostrar entradas durante N segundos")
    ap.add_argument("--log", action="store_true", help="mostrar el registro detallado")
    ap.add_argument("--trace", action="store_true",
                    help="mostrar cada mensaje en hexadecimal (para diagnosticar)")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if a.log else (logging.INFO if a.trace else logging.WARNING),
                        format="%(asctime)s %(levelname)s %(message)s")

    if a.port is None:
        try:
            ports = find_tx_ports()
        except TransportError as e:
            print(e)
            return 2
        if not ports:
            print("No encontré ningún ROBO TX por USB. Indica el puerto, por ejemplo: "
                  "python -m ftrobotx COM5")
            return 1
        for dev, desc in ports:
            print("Encontrado: %s  (%s)" % (dev, desc))

    port = int(a.port) if a.port and a.port.isdigit() else a.port
    try:
        with TXController(port, trace=a.trace) as tx:
            i = tx.info
            print("Conectado a %s" % (tx._transport.name,))
            print("  Nombre      : %s" % i.device_name)
            print("  Firmware    : %s  (zona de datos %s)" % (i.firmware_str, i.ta_version_str))
            print("  Hardware    : %s" % i.hardware_str)
            print("  Bluetooth   : %s" % i.bt_addr)
            ext = [n + 1 for n, on in enumerate(tx.ext_online) if on]
            print("  Extensiones : %s" % (", ".join(map(str, ext)) if ext else "ninguna"))
            if i.firmware_tuple != (1, 30):
                print("  AVISO: esta biblioteca se probó con el protocolo del firmware 1.30.")
            end = time.monotonic() + a.watch
            if a.watch:
                for n in range(P.N_UNI):
                    tx.set_uni_mode(0, n, P.UNI_SWITCH)
                tx.wait_config(0, 0.1)
                print("\nEntradas I1..I8 (1 = cerrada) y contadores C1..C4. Ctrl+C para salir.")
            while time.monotonic() < end:
                inp = tx.get_input(0)
                line = "I: %s   C: %s" % (" ".join(str(1 if v else 0) for v in inp.uni),
                                          " ".join("%5d" % c for c in inp.counter))
                print("\r" + line, end="", flush=True)
                time.sleep(0.1)
            if a.watch:
                print()
            print("Estadística: %s" % tx.stats)
    except (TXError, TransportError) as e:
        print("Error:", e)
        return 1
    except KeyboardInterrupt:
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())

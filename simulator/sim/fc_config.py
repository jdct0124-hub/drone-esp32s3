"""Lee los #define de flight_controller/src/config.h.

El simulador usa los mismos valores que el firmware (orientacion del IMU,
divisor de bateria, PID de partida...) para no tener dos fuentes de verdad.
"""
import os
import re

CONFIG_H = os.path.normpath(os.path.join(
    os.path.dirname(__file__), '..', '..', 'flight_controller', 'src', 'config.h'))

_DEFINE = re.compile(r'^\s*#define\s+([A-Z0-9_]+)\s+(.+?)\s*(?://.*)?$')
_NUMBER = re.compile(r'^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?[fFuU]?$')


def _parse_value(text):
    text = text.strip()
    if text.startswith('{') and text.endswith('}'):
        return [_parse_value(t) for t in text[1:-1].split(',') if t.strip()]
    if _NUMBER.match(text):
        num = text.rstrip('fFuU')
        return float(num) if any(ch in num for ch in '.eE') else int(num)
    return text


def load(path=CONFIG_H):
    """Devuelve {NOMBRE: valor}. Numeros como int/float, {a, b} como lista."""
    values = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            m = _DEFINE.match(line)
            if m:
                values[m.group(1)] = _parse_value(m.group(2))
    return values

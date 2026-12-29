"""Multi-code decoding. Only the exact station ID is used by the estimator."""
import cv2
import numpy as np
from pyzbar.pyzbar import ZBarSymbol, decode


def _read(gray):
    result = []
    for symbol in decode(gray, symbols=[ZBarSymbol.QRCODE]):
        try:
            payload = symbol.data.decode("ascii")
        except UnicodeDecodeError:
            continue
        result.append((payload, np.array([(p.x, p.y) for p in symbol.polygon], np.float64)))
    return result


def detect(image, board=None, *, retry_empty=False):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    raw = _read(gray)
    if board is None:
        return raw
    wanted = {board.payload(d) for d in board.centers}
    ids = [key for key, _ in raw if key in wanted]
    if (not ids and not retry_empty) or len(ids) >= 4 or len(set(ids)) != len(ids):
        return raw
    # A second sampling of the *same* image can avoid module/pixel aliasing.
    # Keep one complete decode, never combine detections between frames.
    larger = cv2.resize(gray, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_LINEAR)
    other = _read(larger)
    keys = [key for key, _ in other if key in wanted]
    if len(keys) != len(set(keys)) or len(keys) > len(ids):
        ratio = np.array(gray.shape[::-1]) / np.array(larger.shape[::-1])
        return [(key, pts * ratio) for key, pts in other]
    return raw

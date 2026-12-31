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
    # FI675 corner labels often cover 100+ px. A slightly smaller sampling
    # suppresses aliasing in blurred images without upscaling the whole 1080p
    # frame. Preserve the original enlargement for distant or unseen tags.
    large = bool(ids) and all(
        len(pts) == 4 and np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1).min()
        >= max(80, 1.5 * board.min_side_px)
        for key, pts in raw if key in wanted)
    factor = .88 if large else 1.5
    scaled = cv2.resize(gray, None, fx=factor, fy=factor, interpolation=cv2.INTER_LINEAR)
    other = _read(scaled)
    keys = [key for key, _ in other if key in wanted]
    if len(keys) != len(set(keys)) or len(keys) > len(ids):
        ratio = np.array(gray.shape[::-1]) / np.array(scaled.shape[::-1])
        return [(key, pts * ratio) for key, pts in other]
    return raw

"""Draw a telemetry overlay on a private preview buffer only, never on the decoder input."""
import cv2
import numpy as np

from .geometry import predicted_centers

DARK = (46, 32, 19)
WHITE = (249, 247, 242)
MINT = (175, 234, 87)
CYAN = (244, 208, 54)
ORANGE = (23, 161, 255)
LINE = cv2.LINE_AA
FONT = cv2.FONT_HERSHEY_SIMPLEX


def draw_missing(out, board, camera, result, scale, band=0):
    h, w = out.shape[:2]
    # A projected center is only a hint. Do not outline it as a decoded tag.
    try:
        predicted = predicted_centers(board, camera, result)
    except (ValueError, cv2.error):
        predicted = {}
    for key, uv in predicted.items():
        if 0 <= uv[0] < w and band < uv[1] < h-band:
            px, py = np.rint(uv).astype(int)
            cv2.circle(out, (px, py), 9, ORANGE, 2, LINE)
            cv2.putText(out, key+"?", (px+12, py-5), FONT, scale, ORANGE, 2, LINE)


def draw(image, board, camera, markers, result, reason, phase):
    out = image.copy()
    h, w = out.shape[:2]
    scale = max(0.36, min(0.62, w / 1630))
    band = round(55 * scale)
    principal = np.array([camera.k[0, 2], camera.k[1, 2]])
    center = result.pixel if result else principal
    wanted = {board.payload(k) for k in board.centers}
    seen = set()
    for payload, polygon in markers:
        if payload not in wanted or len(polygon) < 3:
            continue
        seen.add(payload[-1])
        pts = np.rint(polygon).astype(np.int32)
        color = MINT if result else ORANGE
        cv2.polylines(out, [pts], True, DARK, 4, LINE)
        cv2.polylines(out, [pts], True, color, 2, LINE)
        (tw, th), _ = cv2.getTextSize(payload, FONT, scale * .83, 1)
        mid = pts.mean(axis=0)
        dx, dy = mid - center
        x, y = mid[0]-tw/2, mid[1]+th/2
        if abs(dy) >= abs(dx):
            y = pts[:, 1].min()-10 if dy < 0 else pts[:, 1].max()+th+10
        else:
            x = pts[:, 0].min()-tw-11 if dx < 0 else pts[:, 0].max()+11
        x, y = int(np.clip(x, 6, w-tw-7)), int(np.clip(y, band+th+6, h-band-7))
        cv2.rectangle(out, (x-5, y-th-5), (x+tw+5, y+5), DARK, -1)
        cv2.putText(out, payload, (x, y), FONT, scale*.83, color, 1, LINE)

    p = tuple(np.rint(principal).astype(int))
    cv2.drawMarker(out, p, DARK, cv2.MARKER_CROSS, 22, 4, LINE)
    cv2.drawMarker(out, p, CYAN, cv2.MARKER_CROSS, 22, 2, LINE)
    if result:
        draw_missing(out, board, camera, result, scale, band)
        t = tuple(np.rint(center).astype(int))
        du, dv = center - principal
        if np.hypot(du, dv) >= 32:
            delta = (center - principal) / np.hypot(du, dv)
            start = tuple(np.rint(principal + 10*delta).astype(int))
            end = tuple(np.rint(center - 13*delta).astype(int))
            cv2.arrowedLine(out, start, end, ORANGE, 2, LINE, tipLength=0.25)
        cv2.circle(out, t, 10, DARK, 4, LINE)
        cv2.circle(out, t, 10, ORANGE, 2, LINE)
        cv2.circle(out, t, 3, ORANGE, -1, LINE)
        info = "MAP  %+.3f  %+.3f  %+.3f m     YAW  %+.1f deg     RMS  %.2f px" % (
            *result.center, np.degrees(result.yaw), result.rms)
        offset = "du %+.0f   dv %+.0f px" % (du, dv)
    else:
        info = (reason or "Waiting for the board").encode("ascii", "replace").decode()[:65]
        offset = "NO FIX"
    label = "%s    /    %s    /    QR %d OF 4" % (board.station, phase, len(seen))
    cv2.rectangle(out, (0, 0), (w, band), DARK, -1)
    cv2.rectangle(out, (0, h-band), (w, h), DARK, -1)
    cv2.putText(out, label, (12, int(.72*band)), FONT, scale, MINT if result else WHITE, 1, LINE)
    ow = cv2.getTextSize(offset, FONT, scale, 1)[0][0]
    if w > 540:
        cv2.putText(out, offset, (w-ow-12, int(.72*band)), FONT, scale, ORANGE, 1, LINE)
    cv2.putText(out, info, (12, h-round(.30*band)), FONT, scale*.87, WHITE, 1, LINE)
    return out

#!/usr/bin/env python3
import sys
from pathlib import Path
import cv2


def _resolve_image_path(argv):
    if len(argv) >= 2:
        p = Path(argv[1])
        if not p.is_file():
            raise FileNotFoundError(f"image not found: {p}")
        return p

    # Default candidates (prefer lab_track.png if present)
    base = Path(__file__).resolve().parent
    candidates = [
        base / "lab_track.png",
        base / "lab_map.png",
        base / "lab_overlay2.png",
    ]
    for p in candidates:
        if p.is_file():
            return p
    raise FileNotFoundError("no default image found in src/map_generator")


def main():
    try:
        image_path = _resolve_image_path(sys.argv)
    except Exception as exc:
        print(f"[error] {exc}")
        print("usage: python3 measure_pixel_distance.py [image_path]")
        return 1

    img = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if img is None:
        print(f"[error] failed to load image: {image_path}")
        return 1

    window = "pixel_measure"
    clone = img.copy()
    clicks = []
    stage = 0  # 0: horizontal, 1: vertical

    def _draw_point(im, pt, color):
        cv2.circle(im, pt, 4, color, -1, cv2.LINE_AA)

    def _print_result(kind, p1, p2):
        dx = abs(p2[0] - p1[0])
        dy = abs(p2[1] - p1[1])
        dist = (dx * dx + dy * dy) ** 0.5
        print(f"[{kind}] p1={p1}, p2={p2} | dx={dx:.1f}px dy={dy:.1f}px dist={dist:.2f}px")

    def _reset_view():
        nonlocal clone
        clone = img.copy()
        for i, pt in enumerate(clicks):
            color = (0, 255, 0) if i < 2 else (0, 128, 255)
            _draw_point(clone, pt, color)

    def _on_mouse(event, x, y, flags, param):
        nonlocal stage
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        clicks.append((x, y))
        _reset_view()

        if len(clicks) == 2 and stage == 0:
            _print_result("HORIZ", clicks[0], clicks[1])
            print("Now click two points for VERTICAL distance.")
            stage = 1
        elif len(clicks) == 4 and stage == 1:
            _print_result("VERT", clicks[2], clicks[3])
            print("Done. Press any key to exit.")

    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, _on_mouse)

    print(f"Image: {image_path}")
    print("Click two points for HORIZONTAL distance.")

    while True:
        cv2.imshow(window, clone)
        key = cv2.waitKey(20) & 0xFF
        if key != 255:
            break

    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Render a URL in a terminal without sending it to an external QR service."""
import sys

import cv2


def show(url):
    qr = cv2.QRCodeEncoder_create().encode(url)
    # OpenCV includes two white modules. Add two more and pad to an even height.
    qr = cv2.copyMakeBorder(qr, 2, 3, 2, 2, cv2.BORDER_CONSTANT, value=255)
    for top, bottom in zip(qr[::2], qr[1::2]):
        row = "".join("█▄▀ "[int(a > 0) + 2 * int(b > 0)] for a, b in zip(top, bottom))
        print("\033[30;107m" + row + "\033[0m")


if __name__ == "__main__":
    with open(sys.argv[1]) as access:
        key = next(line.split()[1] for line in access if line.startswith("ROSNET_KEY "))
    show(sys.argv[2] + "#panel?key=" + key)

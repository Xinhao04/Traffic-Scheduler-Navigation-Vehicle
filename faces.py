# ECE 5725 | PiTFT expressions and red target detection
import os
from contextlib import contextmanager

import pygame


def draw_face(screen, mood):
    cream = (255, 239, 199)
    ink = (69, 36, 24)
    pink = (250, 194, 191)
    blush = (145, 64, 73)
    screen.fill(cream)
    draw = pygame.draw
    for x in (100, 220):
        draw.ellipse(screen, pink, (x - 43 if x < 160 else x + 2, 125, 42, 24))
        start = x - 34 if x < 160 else x + 11
        for dx in (0, 9, 18):
            draw.line(screen, blush, (start + dx, 141), (start + dx + 5, 132), 2)
        draw.ellipse(screen, ink, (x - 12, 103, 25, 28))
        draw.circle(screen, cream, (x + 1, 111), 5)
        draw.line(screen, cream, (x - 4, 123), (x + 4, 123), 2)
    focused = mood in ("focused", "surprised")
    for x, sign in ((100, 1), (220, -1)):
        brow = [(x - sign*21, 93), (x - sign*14, 82),
                (x - sign*5, 76), (x + sign*8, 73 + 8*focused)]
        draw.lines(screen, ink, False, brow, 3)
    if mood == "happy":
        draw.ellipse(screen, ink, (148, 142, 24, 31))
        draw.ellipse(screen, (237, 132, 147), (153, 156, 14, 13))
        draw.lines(screen, ink, False, [(143,140),(148,146),(155,145),(160,140),
                                       (165,145),(172,146),(177,140)], 3)
    elif focused:
        draw.lines(screen, ink, False, [(143,146),(149,148),(154,140),(161,144),
                                       (166,147),(173,139),(169,148),(173,155)], 3)
    else:
        draw.ellipse(screen, pink, (148, 127, 24, 12))
        draw.lines(screen, ink, False, [(149,146),(154,149),(160,145),
                                       (166,149),(171,146)], 3)


def sees_red_target(frame):
    import cv2

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    low = cv2.inRange(hsv, (0, 120, 80), (10, 255, 255))
    high = cv2.inRange(hsv, (170, 120, 80), (179, 255, 255))
    mask = low | high
    contours = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )[-2]
    for contour in contours:
        if cv2.contourArea(contour) < frame.shape[0] * frame.shape[1] * 0.01:
            continue
        _, _, width, height = cv2.boundingRect(contour)
        if height > width * 1.2:
            return True
    return False


@contextmanager
def pitft_output(screen, *, rotate_180=True):
    import fcntl
    import struct
    from pathlib import Path

    info = Path("/sys/class/graphics/fb0")
    if "ili9341" not in (info / "name").read_text():
        raise RuntimeError("/dev/fb0 is not the ILI9341 PiTFT on this boot.")

    with open("/dev/fb0", "r+b", buffering=0) as display:
        mode = bytearray(160)
        fcntl.ioctl(display, 0x4600, mode)  # FBIOGET_VSCREENINFO
        width, height, _, _, x, y, bits, _ = struct.unpack_from("8I", mode)
        if bits not in (16, 32):
            raise RuntimeError(f"Unsupported PiTFT pixel depth: {bits}")
        masks = []
        for field in (32, 44, 56):
            offset, length, reversed_bits = struct.unpack_from("3I", mode, field)
            if reversed_bits:
                raise RuntimeError("Unsupported PiTFT pixel layout")
            masks.append(((1 << length) - 1) << offset)
        output = pygame.Surface((width, height), depth=bits, masks=(*masks, 0))
        stride = int((info / "stride").read_text())

        def show():
            scaled = pygame.transform.scale(screen, output.get_size())
            output.blit(pygame.transform.flip(scaled, rotate_180, True), (0, 0))
            pixels = output.get_buffer().raw
            pitch = output.get_pitch()
            row_bytes = width * (bits // 8)
            display.seek(y * stride + x * (bits // 8))
            if stride == pitch == row_bytes:
                display.write(pixels)
            else:
                for row in range(height):
                    display.write(pixels[row * pitch:row * pitch + row_bytes])
                    if row + 1 < height:
                        display.seek(stride - row_bytes, os.SEEK_CUR)

        yield show

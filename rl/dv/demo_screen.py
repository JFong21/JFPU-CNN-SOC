"""A picture of the screen after the chip has learned: the whole board top in simulation, training
at full speed until N curve points have come out of the UART, then back to the normal speed and
one VGA frame grabbed off the pins -> PNG (Pillow). Takes ~N/4 minutes.

  python3 demo_screen.py [--points 70] [--out screen.png]
"""
import argparse

from PIL import Image

import test_board as TB


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--points", type=int, default=70)
    ap.add_argument("--out", default="screen.png")
    a = ap.parse_args()
    frame = 1_680_000
    U, _, F = TB.run_board("demo", [TB.key("2E"), "U %d" % a.points, TB.key("26"),
                                    "W %d" % (40 * frame), "F", "E"])
    print("\n".join(U[-5:]))
    rows = TB.read_vga(F[0])
    img = Image.new("RGB", (640, 480))
    img.putdata([((v >> 8) * 17, ((v >> 4) & 15) * 17, (v & 15) * 17) for r in rows for v in r])
    img.resize((1280, 960), Image.NEAREST).save(a.out)
    print("wrote", a.out)


if __name__ == "__main__":
    main()

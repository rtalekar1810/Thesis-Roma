#!/usr/bin/env python3
"""Save a screenshot of an open window (e.g. RViz or Gazebo) to a PNG file.

  screenshot.py <part of the window title> <out.png>       e.g.  screenshot.py RViz rviz.png

Uses xwininfo (window list) and GTK (window grab); X11 desktops only.
"""
import re
import subprocess
import sys


def find_window(title_part):
    tree = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True).stdout
    best = None
    for line in tree.splitlines():
        m = re.match(r'\s*(0x[0-9a-f]+) "([^"]*)": .* (\d+)x(\d+)\+', line)
        if m and title_part.lower() in m.group(2).lower():
            area = int(m.group(3)) * int(m.group(4))
            if area > 10000 and (best is None or area > best[1]):
                best = (int(m.group(1), 16), area)
    return best[0] if best else None


def grab(title_part, out):
    wid = find_window(title_part)
    if wid is None:
        return False
    import gi
    gi.require_version("Gdk", "3.0")
    gi.require_version("GdkX11", "3.0")
    from gi.repository import Gdk, GdkX11
    win = GdkX11.X11Window.foreign_new_for_display(GdkX11.X11Display.get_default(), wid)
    pb = Gdk.pixbuf_get_from_window(win, 0, 0, win.get_width(), win.get_height())
    if pb is None:
        return False
    pb.savev(out, "png", [], [])
    return True


if __name__ == "__main__":
    ok = grab(sys.argv[1], sys.argv[2])
    print(sys.argv[2] if ok else f"no window matching '{sys.argv[1]}'")
    sys.exit(0 if ok else 1)

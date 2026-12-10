#!/usr/bin/env python3
"""Bring the Gazebo window to the front once it appears.

GNOME does not give focus to windows opened by a background process, so the
Gazebo GUI reliably starts *behind* the terminal and everything else - it looks
like the launch failed when it is actually running fine. `run.sh` runs this in
the background; it polls for the Gazebo window, nudges it fully on-screen (the
WM otherwise parks it across the monitor seam with the titlebar off-screen),
and then raises and activates it.

    python3 sim/raise_window.py             # wait up to 90 s for the GUI
    python3 sim/raise_window.py --timeout 0 # only check once

No dependencies beyond libX11, via ctypes.
"""

import argparse
import ctypes
import ctypes.util
import sys
import time

NET_ACTIVE_WINDOW = b'_NET_ACTIVE_WINDOW'
NET_CLIENT_LIST = b'_NET_CLIENT_LIST'
ACTIVATE_ALLOWED = 0xFFFFFF  # SubstructureRedirectMask | SubstructureNotifyMask
SOURCE_PAGER = 2


class _ClientMessage(ctypes.Structure):
    _fields_ = [('type', ctypes.c_int), ('serial', ctypes.c_ulong),
                ('send_event', ctypes.c_int), ('display', ctypes.c_void_p),
                ('window', ctypes.c_ulong), ('message_type', ctypes.c_ulong),
                ('format', ctypes.c_int), ('data', ctypes.c_long * 5)]


class _Event(ctypes.Union):
    _fields_ = [('type', ctypes.c_int), ('xclient', _ClientMessage),
                ('pad', ctypes.c_long * 24)]


class _XClassHint(ctypes.Structure):
    _fields_ = [('res_name', ctypes.c_char_p), ('res_class', ctypes.c_char_p)]


def _open(display):
    x = ctypes.CDLL(ctypes.util.find_library('X11'))
    x.XOpenDisplay.restype = ctypes.c_void_p
    x.XOpenDisplay.argtypes = [ctypes.c_char_p]
    x.XDefaultRootWindow.restype = ctypes.c_ulong
    x.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
    x.XInternAtom.restype = ctypes.c_ulong
    x.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    x.XGetWindowProperty.argtypes = [
        ctypes.c_void_p, ctypes.c_ulong, ctypes.c_ulong, ctypes.c_long,
        ctypes.c_long, ctypes.c_int, ctypes.c_ulong,
        ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_ulong),
        ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong))]
    x.XGetClassHint.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                                ctypes.POINTER(_XClassHint)]
    x.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                             ctypes.POINTER(ctypes.c_char_p)]
    x.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    x.XSetInputFocus.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                                 ctypes.c_int, ctypes.c_ulong]
    x.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int,
                             ctypes.c_long, ctypes.POINTER(_Event)]
    x.XTranslateCoordinates.argtypes = [
        ctypes.c_void_p, ctypes.c_ulong, ctypes.c_ulong, ctypes.c_int,
        ctypes.c_int, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_ulong)]
    x.XGetGeometry.argtypes = [
        ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong),
        ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint),
        ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint)]
    x.XDisplayWidth.argtypes = [ctypes.c_void_p, ctypes.c_int]
    x.XDisplayWidth.restype = ctypes.c_int
    x.XDisplayHeight.argtypes = [ctypes.c_void_p, ctypes.c_int]
    x.XDisplayHeight.restype = ctypes.c_int
    x.XFlush.argtypes = [ctypes.c_void_p]
    x.XCloseDisplay.argtypes = [ctypes.c_void_p]
    dpy = x.XOpenDisplay(display.encode())
    if not dpy:
        raise RuntimeError('cannot open X display %r' % display)
    return x, ctypes.c_void_p(dpy)


def _client_list(x, dpy):
    root = x.XDefaultRootWindow(dpy)
    atom = x.XInternAtom(dpy, NET_CLIENT_LIST, 0)
    actual_type, actual_format = ctypes.c_ulong(), ctypes.c_int()
    nitems, bytes_after = ctypes.c_ulong(), ctypes.c_ulong()
    data = ctypes.POINTER(ctypes.c_ulong)()
    status = x.XGetWindowProperty(
        dpy, root, atom, 0, 4096, 0, 0,
        ctypes.byref(actual_type), ctypes.byref(actual_format),
        ctypes.byref(nitems), ctypes.byref(bytes_after), ctypes.byref(data))
    if status != 0 or not data:
        return []
    try:
        return [data[i] for i in range(nitems.value)]
    finally:
        ctypes.CDLL(ctypes.util.find_library('X11')).XFree(data)


def _is_gazebo(x, dpy, win):
    # WM_CLASS is (name, class) = (ign-gazebo-gui, Gazebo GUI); check both, and
    # the WM_NAME, because the order is easy to get backwards.
    hint = _XClassHint()
    if x.XGetClassHint(dpy, win, ctypes.byref(hint)):
        for part in (hint.res_name, hint.res_class):
            if part and (b'ign-gazebo-gui' in part or b'Gazebo' in part):
                return True
    name = ctypes.c_char_p()
    if x.XFetchName(dpy, win, ctypes.byref(name)) and name.value:
        return b'Gazebo' in name.value
    return False


def _move_on_screen(x, dpy, win):
    """Nudge the window fully on-screen if its titlebar is out of reach.

    Mutter places the Gazebo window across the monitor seam, which can leave the
    titlebar at a negative y where it cannot be grabbed. Move-only (size is
    preserved), via _NET_MOVERESIZE_WINDOW so the WM moves the frame, not just
    the client.
    """
    root = x.XDefaultRootWindow(dpy)
    screen_w = x.XDisplayWidth(dpy, 0)
    screen_h = x.XDisplayHeight(dpy, 0)

    pos_x, pos_y = ctypes.c_int(), ctypes.c_int()
    child = ctypes.c_ulong()
    if not x.XTranslateCoordinates(dpy, win, root, 0, 0,
                                   ctypes.byref(pos_x), ctypes.byref(pos_y),
                                   ctypes.byref(child)):
        return

    root_ret, geo_x, geo_y = ctypes.c_ulong(), ctypes.c_int(), ctypes.c_int()
    width, height = ctypes.c_uint(), ctypes.c_uint()
    border, depth = ctypes.c_uint(), ctypes.c_uint()
    if not x.XGetGeometry(dpy, win, ctypes.byref(root_ret),
                          ctypes.byref(geo_x), ctypes.byref(geo_y),
                          ctypes.byref(width), ctypes.byref(height),
                          ctypes.byref(border), ctypes.byref(depth)):
        return
    if width.value <= 1 or height.value <= 1:
        return

    # Leave room for the titlebar (about 40 px) above the window.
    cur_x, cur_y = pos_x.value, pos_y.value
    new_x = min(max(cur_x, 0), max(screen_w - width.value, 0))
    new_y = min(max(cur_y, 40), max(screen_h - height.value, 40))
    if (new_x, new_y) == (cur_x, cur_y):
        return

    ev = _Event()
    ev.xclient.type = 33  # ClientMessage
    ev.xclient.send_event = 1
    ev.xclient.display = dpy
    ev.xclient.window = win
    ev.xclient.message_type = x.XInternAtom(dpy, b'_NET_MOVERESIZE_WINDOW', 0)
    ev.xclient.format = 32
    ev.xclient.data[0] = 1 | (0x3 << 8)  # NorthWest gravity; x and y are given
    ev.xclient.data[1] = new_x
    ev.xclient.data[2] = new_y
    x.XSendEvent(dpy, root, 0, ACTIVATE_ALLOWED, ctypes.byref(ev))
    x.XFlush(dpy)


def _activate(x, dpy, win):
    ev = _Event()
    ev.xclient.type = 33  # ClientMessage
    ev.xclient.send_event = 1
    ev.xclient.display = dpy
    ev.xclient.window = win
    ev.xclient.message_type = x.XInternAtom(dpy, NET_ACTIVE_WINDOW, 0)
    ev.xclient.format = 32
    ev.xclient.data[0] = SOURCE_PAGER
    ev.xclient.data[1] = 0

    root = x.XDefaultRootWindow(dpy)
    x.XSendEvent(dpy, root, 0, ACTIVATE_ALLOWED, ctypes.byref(ev))
    x.XRaiseWindow(dpy, win)
    x.XSetInputFocus(dpy, win, 2, 0)  # RevertToParent, CurrentTime
    x.XFlush(dpy)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--display', default=None)
    ap.add_argument('--timeout', type=float, default=90.0,
                    help='seconds to wait for the window (0 = check once)')
    args = ap.parse_args()

    import os
    display = args.display or os.environ.get('DISPLAY') or ':1'

    try:
        x, dpy = _open(display)
    except (RuntimeError, OSError) as e:
        print('raise_window: %s' % e, file=sys.stderr)
        return 1

    end = time.time() + max(args.timeout, 0)
    while True:
        for win in _client_list(x, dpy):
            if _is_gazebo(x, dpy, win):
                _move_on_screen(x, dpy, win)
                _activate(x, dpy, win)
                x.XCloseDisplay(dpy)
                print('raise_window: raised Gazebo')
                return 0
        if time.time() >= end:
            x.XCloseDisplay(dpy)
            print('raise_window: no Gazebo window found on %s' % display,
                  file=sys.stderr)
            return 1
        time.sleep(1.0)


if __name__ == '__main__':
    sys.exit(main())

"""Place other programs' windows on the screen, with the X11 library that Qt already needs.

RViz and Gazebo cannot be told where to open in a way that fits every screen, so the settings window moves them.
"""
import ctypes
import ctypes.util


class _Attributes(ctypes.Structure):
    _fields_ = [(n, ctypes.c_int) for n in ('x', 'y', 'width', 'height', 'border', 'depth')] + [
        ('visual', ctypes.c_void_p), ('root', ctypes.c_ulong)] + [(n, ctypes.c_int) for n in ('kind', 'bit', 'win', 'backing')] + [
        ('planes', ctypes.c_ulong), ('pixel', ctypes.c_ulong), ('save', ctypes.c_int), ('colormap', ctypes.c_ulong)] + [
        (n, ctypes.c_int) for n in ('installed', 'map_state')] + [(n, ctypes.c_long) for n in ('all', 'your', 'no')] + [
        ('override', ctypes.c_int), ('screen', ctypes.c_void_p)]


class _ClassHint(ctypes.Structure):
    _fields_ = [('name', ctypes.c_void_p), ('kind', ctypes.c_void_p)]


class Screen:
    """The X11 screen. `ok` is False when there is none, and then nothing moves."""

    def __init__(self):
        self.x = self.display = None
        name = ctypes.util.find_library('X11')
        if not name:
            return
        x = ctypes.CDLL(name)
        x.XOpenDisplay.restype = ctypes.c_void_p
        x.XOpenDisplay.argtypes = [ctypes.c_char_p]
        x.XDefaultRootWindow.restype = ctypes.c_ulong
        x.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        x.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong] + [ctypes.c_void_p] * 4
        x.XGetClassHint.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_void_p]
        x.XGetWindowAttributes.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_void_p]
        x.XMoveResizeWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_int, ctypes.c_uint, ctypes.c_uint]
        for call in ('XRaiseWindow', 'XMapWindow', 'XUnmapWindow'):
            getattr(x, call).argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        for call in ('XFree', 'XFlush', 'XSync'):
            getattr(x, call).argtypes = [ctypes.c_void_p] + ([ctypes.c_int] if call == 'XSync' else [])
        # A window may close between finding and moving it; X11 would otherwise end this program.
        self.ignore = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)(lambda *_: 0)
        self.x, self.display = x, x.XOpenDisplay(None)

    @property
    def ok(self):
        return bool(self.display)

    def windows(self):
        """{program name in lower case: [window id]} of every visible named window."""
        found = {}
        if not self.ok:
            return found
        previous = self._quiet()
        todo = [self.x.XDefaultRootWindow(self.display)]
        while todo:
            window = todo.pop()
            for child in self._children(window):
                hint, about = _ClassHint(), _Attributes()
                if (self.x.XGetClassHint(self.display, child, ctypes.byref(hint)) and hint.name
                        and self.x.XGetWindowAttributes(self.display, child, ctypes.byref(about))):
                    if about.map_state == 2 and about.width > 200 and about.height > 200:
                        found.setdefault(ctypes.string_at(hint.name).decode(errors='replace').lower(), []).append(child)
                todo.append(child)
        self._restore(previous)
        return found

    def place(self, window, x, y, width, height, front=False):
        """Move a window. With front it is also shown anew, because only a newly shown window comes to the front here."""
        previous = self._quiet()
        if front:
            self.x.XUnmapWindow(self.display, window)
            self.x.XSync(self.display, 0)
            self.x.XMapWindow(self.display, window)
        self.x.XMoveResizeWindow(self.display, window, int(x), int(y), int(width), int(height))
        self.x.XRaiseWindow(self.display, window)
        self._restore(previous)

    def _children(self, window):
        root, parent, items, count = ctypes.c_ulong(), ctypes.c_ulong(), ctypes.POINTER(ctypes.c_ulong)(), ctypes.c_uint()
        if not self.x.XQueryTree(self.display, window, ctypes.byref(root), ctypes.byref(parent), ctypes.byref(items), ctypes.byref(count)):
            return []
        children = items[:count.value]
        if items:
            self.x.XFree(items)
        return children

    def _quiet(self):
        self.x.XSetErrorHandler.restype = ctypes.c_void_p
        self.x.XSetErrorHandler.argtypes = [ctypes.c_void_p]
        return self.x.XSetErrorHandler(ctypes.cast(self.ignore, ctypes.c_void_p))

    def _restore(self, previous):
        self.x.XSync(self.display, 0)
        self.x.XSetErrorHandler(previous)

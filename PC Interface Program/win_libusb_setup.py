# Windows-specific runtime helper for locating and exposing the libusb DLL
# required by USB/CAN interface libraries.

from __future__ import annotations
import os

def setup_libusb_for_windows() -> None:
    """Make the bundled libusb DLL discoverable on Windows.

    Some Python USB/CAN dependencies rely on libusb-1.0.dll being available
    on the DLL search path at runtime. This helper locates the DLL inside the
    installed libusb package and adds its directory to the process search path.

    On non-Windows platforms, or if the DLL cannot be found, this function
    exits quietly without raising an exception.
    """
    
    if os.name != "nt":
        return
    try:
        import libusb  # type: ignore
        import pathlib, platform

        # Map the current machine architecture to the packaged Windows DLL folder name.
        arch = platform.machine().lower()
        if "arm" in arch:
            dll_arch = "arm64"
        elif "64" in arch or arch in ("amd64", "x86_64"):
            dll_arch = "x86_64"
        else:
            dll_arch = "x86"

        p = pathlib.Path(libusb.__file__).resolve()
        # Prefer the architecture-specific packaged DLL, then fall back to any matching DLL.
        candidates = list(p.parent.rglob(f"_platform/windows/{dll_arch}/libusb-1.0.dll"))
        if not candidates:
            candidates = list(p.parent.rglob("libusb-1.0.dll"))
        if not candidates:
            return

        dll_dir = str(candidates[0].parent)
        os.environ["PATH"] = dll_dir + ";" + os.environ.get("PATH", "")
        try:
            os.add_dll_directory(dll_dir)
        except Exception:
            pass
    except Exception:
        return

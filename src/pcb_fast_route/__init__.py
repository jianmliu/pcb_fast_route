"""pcb-fast-route: C-accelerated 45-degree Grid A* PCB autorouter, SA placer, post-route engineering/DFM gates, SI/PI repairs and simulation."""
import ctypes
import os
import subprocess

__version__ = "0.2.0"

PKG_DIR = os.path.dirname(os.path.abspath(__file__))
C_SRC = os.path.join(PKG_DIR, "_grid_astar.c")
SO_PATH = os.path.join(PKG_DIR, "_grid_astar.so")


def compile_kernel(force: bool = False) -> str:
    """Compile _grid_astar.c into a native shared library and return its path."""
    if force or not os.path.exists(SO_PATH) or os.path.getmtime(C_SRC) > os.path.getmtime(SO_PATH):
        subprocess.check_call(["cc", "-O3", "-shared", "-fPIC", "-o", SO_PATH, C_SRC])
    return SO_PATH


def load_kernel() -> ctypes.CDLL:
    """Compile (if needed) and load the native _grid_astar C library."""
    return ctypes.CDLL(compile_kernel())

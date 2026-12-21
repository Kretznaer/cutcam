#!/usr/bin/env python3
"""Aligera la instalación de CutCAM quitando lo que no usa:
- de PyQt5, las partes de Qt que no hacen falta (3D, QML, multimedia, mapas, Bluetooth, red,
  bases de datos, traducciones…);
- de numpy, PyMuPDF, ezdxf, Pillow y fontTools, sus pruebas internas y los archivos de código
  fuente C/C++ que solo sirven para compilarlas.

Se ejecuta solo desde los instaladores y al actualizar. Es seguro: primero mueve los archivos a
una carpeta temporal, comprueba que CutCAM puede abrir ventanas y, si algo falla, los devuelve.

Uso:  python aligerar.py      (con el Python del entorno de CutCAM)
"""
import importlib.util
import os
import re
import shutil
import subprocess
import sys
import tempfile

# Módulos de Qt que se conservan (el resto se elimina)
KEEP = {"Core", "Gui", "Widgets", "Svg", "DBus", "XcbQpa", "WaylandClient"}
# Carpetas de complementos (plugins) que se conservan
KEEP_PLUGINS = {"platforms", "platformthemes", "platforminputcontexts", "imageformats", "iconengines",
                "styles", "xcbglintegrations", "wayland-decoration-client",
                "wayland-graphics-integration-client", "wayland-shell-integration"}
# Complementos sueltos que no hacen falta dentro de esas carpetas
DROP_PLUGIN_FILES = re.compile(r"(webgl|vnc|eglfs|linuxfb|minimalegl|qpdf)", re.I)
# Otros archivos de Windows que solo usan los módulos eliminados
DROP_EXTRA = re.compile(r"^(opengl32sw\.dll|libcrypto.*\.dll|libssl.*\.dll|libeay32\.dll|ssleay32\.dll)$", re.I)

QT_LIB = re.compile(r"^(?:lib)?Qt5([A-Za-z0-9]+?)\.(?:so(?:\.\d+)*|dll)$")
BINDING = re.compile(r"^(Qt[A-Za-z0-9]*|_QOpenGLFunctions\w*|QAxContainer|pylupdate|pyrcc)"
                     r"(?:\.abi3\.so|\.cpython[^/]*\.so|\.pyd|\.pyi)$")


def find_pyqt():
    spec = importlib.util.find_spec("PyQt5")
    if spec is None or not spec.submodule_search_locations:
        return None
    return list(spec.submodule_search_locations)[0]


def candidates(pq):
    """Rutas (archivos o carpetas) que se pueden quitar."""
    out = []
    qt = os.path.join(pq, "Qt5") if os.path.isdir(os.path.join(pq, "Qt5")) else os.path.join(pq, "Qt")
    # vinculaciones de Python de módulos no usados
    for f in os.listdir(pq):
        m = BINDING.match(f)
        if m and m.group(1)[2:] not in KEEP:
            out.append(os.path.join(pq, f))
    b = os.path.join(pq, "bindings")
    if os.path.isdir(b):
        for f in os.listdir(b):
            if f.startswith("Qt") and f[2:] not in KEEP:
                out.append(os.path.join(b, f))
    if not os.path.isdir(qt):
        return out
    for d in ("qml", "qsci", "translations", "resources"):
        p = os.path.join(qt, d)
        if os.path.isdir(p):
            out.append(p)
    # bibliotecas de Qt (lib/ en Linux, bin/ en Windows)
    for d in ("lib", "bin"):
        p = os.path.join(qt, d)
        if not os.path.isdir(p):
            continue
        for f in os.listdir(p):
            m = QT_LIB.match(f)
            if (m and m.group(1) not in KEEP) or DROP_EXTRA.match(f):
                out.append(os.path.join(p, f))
    # complementos
    pl = os.path.join(qt, "plugins")
    if os.path.isdir(pl):
        for d in os.listdir(pl):
            p = os.path.join(pl, d)
            if d not in KEEP_PLUGINS:
                out.append(p)
            elif os.path.isdir(p):
                out += [os.path.join(p, f) for f in os.listdir(p) if DROP_PLUGIN_FILES.search(f)]
    return out


LIBS = ("numpy", "PIL", "pymupdf", "fitz", "ezdxf", "fontTools", "svgelements", "serial")
SRC_EXT = (".c", ".cpp", ".cxx", ".h", ".hpp", ".pyx", ".pxd", ".pxi")


def lib_candidates(site):
    """Pruebas internas y código fuente C/C++ de las demás librerías."""
    out = []
    for name in LIBS:
        root = os.path.join(site, name)
        if not os.path.isdir(root):
            continue
        dev = os.path.join(root, "mupdf-devel")
        if os.path.isdir(dev):
            out.append(dev)
        for r, ds, fs in os.walk(root):
            if r.startswith(dev):
                continue
            for d in list(ds):
                if d in ("tests", "test", "mupdf-devel"):
                    if d != "mupdf-devel":
                        out.append(os.path.join(r, d))
                    ds.remove(d)
            out += [os.path.join(r, f) for f in fs if f.endswith(SRC_EXT)]
    return out


def size_of(p):
    if os.path.isfile(p) or os.path.islink(p):
        return os.path.getsize(p)
    return sum(os.path.getsize(os.path.join(r, f)) for r, _, fs in os.walk(p) for f in fs)


TEST = r"""
import os, sys
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5 import QtCore, QtGui, QtWidgets, QtSvg
app = QtWidgets.QApplication(sys.argv)
w = QtWidgets.QMainWindow(); v = QtWidgets.QGraphicsView(QtWidgets.QGraphicsScene())
w.setCentralWidget(v); w.show(); app.processEvents()
img = QtGui.QImage(10, 10, QtGui.QImage.Format_RGB32); img.fill(0)
assert img.save(os.path.join(sys.argv[1], "t.png")) and img.save(os.path.join(sys.argv[1], "t.jpg"))
import numpy, PIL.Image, fitz, ezdxf, svgelements, serial
d = sys.argv[2]
if os.path.isdir(os.path.join(d, "ejemplos")):
    e = os.path.join(d, "ejemplos")
    doc = ezdxf.readfile(os.path.join(e, "prueba.dxf")); assert len(doc.modelspace()) > 0
    pg = fitz.open(os.path.join(e, "prueba.pdf"))[0]; assert pg.get_drawings()
    PIL.Image.open(os.path.join(e, "prueba_imagen.png")).convert("1")
    svgelements.SVG.parse(os.path.join(e, "prueba.svg"))
numpy.linalg.inv(numpy.eye(3))
print("ok")
"""


def works(tmp):
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        r = subprocess.run([sys.executable, "-c", TEST, tmp, here], capture_output=True, text=True, timeout=120)
        return r.returncode == 0 and "ok" in r.stdout
    except Exception:
        return False


def main():
    pq = find_pyqt()
    if not pq:
        print("PyQt5 no está instalado; nada que aligerar.")
        return 0
    items = candidates(pq) + lib_candidates(os.path.dirname(pq))
    items = [p for p in items if os.path.exists(p)]
    if not items:
        print("La instalación ya estaba aligerada.")
        return 0
    total = sum(size_of(p) for p in items)
    tmp = tempfile.mkdtemp(prefix="cutcam_aligerar_")
    moved = []
    try:
        for k, p in enumerate(items):
            dst = os.path.join(tmp, f"{k}_{os.path.basename(p)}")
            shutil.move(p, dst)
            moved.append((p, dst))
        if not works(tmp):
            for p, dst in reversed(moved):
                shutil.move(dst, p)
            print("Aviso: no se pudo aligerar sin afectar al programa; se dejó todo como estaba.")
            return 0
    except Exception as e:
        for p, dst in reversed(moved):
            if os.path.exists(dst) and not os.path.exists(p):
                shutil.move(dst, p)
        print(f"Aviso: no se pudo aligerar la instalación ({e}); se dejó todo como estaba.")
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f"Instalación aligerada: se liberaron {total / 1e6:.0f} MB que CutCAM no usa.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

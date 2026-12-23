#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
CutCAM - Software CAM y de control para corte y grabado láser (GRBL)
Pensado para la Creality Falcon 5W (también sirve para otros láser de diodo GRBL).

Funciones:
  * Importar SVG y DXF (capas por color)
  * Mover, escalar y rotar diseños sobre la cama
  * Capas con velocidad, potencia y pasadas
  * Optimización de corte: piezas interiores primero + recorrido más corto
  * Vista previa de recorrido y tiempo estimado
  * Conexión USB a GRBL: consola, jog, encuadre, iniciar/pausar/detener
  * Exportar G-code

Dependencias:  pip install PyQt5 pyserial svgelements ezdxf numpy pymupdf
"""
import sys
import os
import re
import math
import time
import queue
import threading
import json
import tempfile
from collections import deque
from dataclasses import dataclass

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt, pyqtSignal

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # la app sigue funcionando para diseñar/exportar
    serial = None

APP_NAME = "CutCAM"
APP_VERSION = "1.6.1"
PX_TO_MM = 25.4 / 96.0      # SVG: 96 px por pulgada
CURVE_STEP_MM = 0.25        # resolución al convertir curvas en segmentos


# ════════════════════════════════════════════════════════════════════════
#  IMPORTACIÓN DE ARCHIVOS  →  {color_hex: [np.array(N,2) en mm, Y hacia arriba]}
# ════════════════════════════════════════════════════════════════════════
def _normalize(layers):
    """Mueve el diseño para que su esquina inferior izquierda quede en (0,0)."""
    pts = [p for polys in layers.values() for p in polys]
    if not pts:
        raise ValueError("El archivo no contiene trazos vectoriales compatibles.")
    allp = np.vstack(pts)
    mn = allp.min(axis=0)
    return {c: [p - mn for p in polys] for c, polys in layers.items()}


def _normalize_shapes(shapes):
    """Lista de formas [(color, [polilíneas])] con su esquina inferior izquierda en (0,0)."""
    pts = [p for _, polys in shapes for p in polys]
    if not pts:
        raise ValueError("El archivo no contiene trazos vectoriales compatibles.")
    mn = np.vstack(pts).min(axis=0)
    return [(c, [p - mn for p in polys]) for c, polys in shapes]


def _clean(poly):
    """Quita puntos repetidos (segmentos de menos de 0.01 mm)."""
    poly = np.asarray(poly, dtype=float)
    if len(poly) < 2:
        return poly
    keep = [0]
    for i in range(1, len(poly)):
        if np.hypot(*(poly[i] - poly[keep[-1]])) > 0.01:
            keep.append(i)
    return poly[keep]


def _svg_color(c):
    if c is None or getattr(c, "value", None) is None:
        return None
    return "#%02x%02x%02x" % (c.red, c.green, c.blue)


def load_svg(path):
    from svgelements import (SVG, Shape, Path, Move, Line, Close)
    svg = SVG.parse(path, reify=True, ppi=96)
    shapes = []
    for el in svg.elements():
        if not isinstance(el, Shape):
            continue
        if str(el.values.get("visibility", "")) == "hidden" or \
           str(el.values.get("display", "")) == "none":
            continue
        color = _svg_color(el.stroke) or _svg_color(el.fill) or "#000000"
        try:
            p = abs(Path(el))
        except Exception:
            continue
        polys, cur = [], []
        for seg in p:
            if isinstance(seg, Move):
                if len(cur) > 1:
                    polys.append(cur)
                cur = [(seg.end.x, seg.end.y)]
                continue
            if seg.start is None or seg.end is None:
                continue
            if not cur:
                cur = [(seg.start.x, seg.start.y)]
            if isinstance(seg, (Line, Close)):
                cur.append((seg.end.x, seg.end.y))
            else:  # curvas: Bézier, arcos...
                try:
                    L = seg.length(error=1e-4) * PX_TO_MM
                except Exception:
                    L = 10
                n = max(4, int(math.ceil(L / CURVE_STEP_MM)))
                pts = seg.npoint(np.linspace(0, 1, n + 1)[1:])
                cur.extend(map(tuple, pts))
        if len(cur) > 1:
            polys.append(cur)
        sp = []
        for poly in polys:
            a = np.array(poly, dtype=float) * PX_TO_MM
            a[:, 1] *= -1  # SVG tiene Y hacia abajo; la máquina hacia arriba
            a = _clean(a)
            if len(a) > 1:
                sp.append(a)
        if sp:
            shapes.append((color, sp))     # cada elemento del SVG = un objeto
    return _normalize_shapes(shapes)


def load_dxf(path):
    import ezdxf
    from ezdxf import path as ezpath
    from ezdxf import colors as ezcolors

    doc = ezdxf.readfile(path)
    units = doc.header.get("$INSUNITS", 4)
    factor = {1: 25.4, 2: 304.8, 4: 1.0, 5: 10.0, 6: 1000.0}.get(units, 1.0)

    def layer_ok(name):
        lay = doc.layers.get(name) if doc.layers.has_entry(name) else None
        return lay is None or (lay.is_on() and not lay.is_frozen())

    def color_of(e):
        if e.dxf.hasattr("true_color"):
            return "#%02x%02x%02x" % ezcolors.int2rgb(e.dxf.true_color)
        c = e.dxf.get("color", 256)
        if c == 256 and doc.layers.has_entry(e.dxf.layer):
            lay = doc.layers.get(e.dxf.layer)
            if lay.dxf.hasattr("true_color"):
                return "#%02x%02x%02x" % ezcolors.int2rgb(lay.dxf.true_color)
            c = abs(lay.color)
        if c in (0, 7, 256):
            return "#000000"
        return "#%02x%02x%02x" % tuple(ezcolors.aci2rgb(c))

    supported = {"LINE", "LWPOLYLINE", "POLYLINE", "CIRCLE", "ARC",
                 "ELLIPSE", "SPLINE"}

    def walk(entities, depth=0):
        for e in entities:
            if e.dxftype() == "INSERT" and depth < 8:
                try:
                    yield from walk(e.virtual_entities(), depth + 1)
                except Exception:
                    pass
            else:
                yield e

    shapes = []
    for e in walk(doc.modelspace()):
        if e.dxftype() not in supported or not layer_ok(e.dxf.layer):
            continue
        try:
            p = ezpath.make_path(e)
        except Exception:
            continue
        col = color_of(e)
        sp = []
        for sub in p.sub_paths():
            pts = [(v.x, v.y) for v in sub.flattening(0.05)]
            a = _clean(np.array(pts, dtype=float) * factor)
            if len(a) > 1:
                sp.append(a)
        if sp:
            shapes.append((col, sp))       # cada entidad del DXF = un objeto
    return _normalize_shapes(shapes)


def _open_pdf(path):
    try:
        import pymupdf as fitz
    except ImportError:
        try:
            import fitz
        except ImportError:
            raise ValueError("Para abrir PDF/AI instala PyMuPDF:  pip install pymupdf")
    try:
        return fitz.open(path, filetype="pdf")
    except Exception:
        if path.lower().endswith(".ai"):
            raise ValueError("Este .ai no tiene contenido PDF. En Illustrator usa 'Guardar como' "
                             "y marca 'Crear archivo compatible con PDF', o exporta a PDF/SVG.")
        raise


def pdf_page_count(path):
    return len(_open_pdf(path))


def load_pdf(path, page_index=0):
    """Vectores de una página PDF (o .ai compatible con PDF). Los textos deben
    estar convertidos a contornos; las imágenes incrustadas se ignoran."""
    doc = _open_pdf(path)
    page = doc[page_index]
    PT = 25.4 / 72.0  # puntos → mm
    shapes = []
    dp = []           # polilíneas del dibujo actual

    def rgb(c):
        return "#%02x%02x%02x" % tuple(int(round(max(0, min(1, v)) * 255)) for v in c[:3])

    def flush(cur, closed, color):
        if len(cur) > 1:
            if closed and np.hypot(cur[0][0] - cur[-1][0], cur[0][1] - cur[-1][1]) > 1e-6:
                cur.append(cur[0])
            a = np.array(cur, dtype=float) * PT
            a[:, 1] *= -1
            a = _clean(a)
            if len(a) > 1:
                dp.append(a)

    for d in page.get_drawings():
        stroke, fill = d.get("color"), d.get("fill")
        if stroke is None and fill is None:
            continue
        if stroke is None and fill is not None and min(fill[:3]) > 0.98:
            continue  # fondos/rellenos blancos
        color = rgb(stroke if stroke is not None else fill)
        closed = bool(d.get("closePath")) or fill is not None
        cur = []
        dp.clear()
        for it in d["items"]:
            op = it[0]
            if op == "re":
                flush(cur, closed, color); cur = []
                r = it[1]
                flush([(r.x0, r.y0), (r.x1, r.y0), (r.x1, r.y1), (r.x0, r.y1), (r.x0, r.y0)],
                      False, color)
                continue
            if op == "qu":
                flush(cur, closed, color); cur = []
                q = it[1]
                pts = [q.ul, q.ur, q.lr, q.ll, q.ul]
                flush([(p.x, p.y) for p in pts], False, color)
                continue
            start = it[1]
            if cur and np.hypot(cur[-1][0] - start.x, cur[-1][1] - start.y) > 1e-3:
                flush(cur, False, color)
                cur = []
            if not cur:
                cur = [(start.x, start.y)]
            if op == "l":
                cur.append((it[2].x, it[2].y))
            elif op == "c":
                p0, p1, p2, p3 = [np.array([p.x, p.y]) for p in it[1:5]]
                L = (np.linalg.norm(p1 - p0) + np.linalg.norm(p2 - p1) +
                     np.linalg.norm(p3 - p2)) * PT
                n = max(4, int(math.ceil(L / CURVE_STEP_MM)))
                t = np.linspace(0, 1, n + 1)[1:, None]
                pts = ((1 - t) ** 3) * p0 + 3 * ((1 - t) ** 2) * t * p1 + \
                      3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3
                cur.extend(map(tuple, pts))
        flush(cur, closed, color)
        if dp:
            shapes.append((color, list(dp)))   # cada trazo del PDF = un objeto
    return _normalize_shapes(shapes)


def load_file(path, page_index=0):
    ext = os.path.splitext(path)[1].lower()
    if ext == ".svg":
        return load_svg(path)
    if ext == ".dxf":
        return load_dxf(path)
    if ext in (".pdf", ".ai"):
        return load_pdf(path, page_index)
    raise ValueError("Formato no soportado: " + ext)


# ════════════════════════════════════════════════════════════════════════
#  CAPAS Y CONFIGURACIÓN
# ════════════════════════════════════════════════════════════════════════
@dataclass
class Layer:
    color: str
    enabled: bool = True
    speed: int = 400       # mm/min
    power: float = 100.0   # %
    passes: int = 1
    show: bool = True      # visible en el lienzo (no afecta a la salida)
    name: str = ""         # nombre para identificar la calibración (p. ej. "MDF 3 mm corte")


class Config:
    """Ajustes guardados entre sesiones (QSettings)."""
    def __init__(self):
        self.s = QtCore.QSettings("CutCAM", "CutCAM")
        if not self.s.allKeys():          # migrar ajustes de cuando se llamaba LaserPy
            old = QtCore.QSettings("LaserPy", "LaserPy")
            for k in old.allKeys():
                self.s.setValue(k, old.value(k))
            self.s.sync()

    def get(self, key, default, typ):
        v = self.s.value(key, default)
        try:
            return typ(v)
        except (TypeError, ValueError):
            return default

    # ── máquinas (camas): varias guardadas, una activa ──
    MACHINE_KEYS = ("bed_w", "bed_h", "smax", "rapid", "baud")

    def machines(self):
        ms = self.get_json("machines", None)
        if not ms:      # primera vez: se crea la Falcon con los valores que hubiera
            ms = [dict(id="falcon5w", name="Creality Falcon 5W",
                       bed_w=self.get("bed_w", 400.0, float), bed_h=self.get("bed_h", 415.0, float),
                       smax=self.get("smax", 1000, int), rapid=self.get("rapid", 6000, int),
                       baud=self.get("baud", 115200, int))]
            self.set_json("machines", ms)
            self.set("active_machine", "falcon5w")
            old = self.get_json("layer_profiles", None)
            if old:
                self.set_json("layer_profiles_falcon5w", old)
        return ms

    def set_machines(self, ms):
        self.set_json("machines", ms)

    @property
    def active_id(self):
        ms = self.machines()
        a = str(self.s.value("active_machine", ms[0]["id"]))
        return a if any(m["id"] == a for m in ms) else ms[0]["id"]

    def set_active(self, mid):
        self.set("active_machine", mid)
        self.s.sync()

    def machine(self):
        a = self.active_id
        return next(m for m in self.machines() if m["id"] == a)

    def set_machine_value(self, key, value):
        ms = self.machines()
        for m in ms:
            if m["id"] == self.active_id:
                m[key] = value
        self.set_machines(ms)

    @property
    def bed_w(self): return float(self.machine().get("bed_w", 400.0))
    @property
    def bed_h(self): return float(self.machine().get("bed_h", 415.0))
    @property
    def smax(self): return int(self.machine().get("smax", 1000))
    @property
    def rapid(self): return int(self.machine().get("rapid", 6000))
    @property
    def baud(self): return int(self.machine().get("baud", 115200))
    @property
    def speed_unit(self): return str(self.s.value("speed_unit", "mm/min"))
    @property
    def dark(self): return str(self.s.value("dark", "false")).lower() in ("true", "1")

    def set(self, key, value):
        self.s.setValue(key, value)

    def get_json(self, key, default):
        try:
            v = self.s.value(key, "")
            return json.loads(v) if v else default
        except (TypeError, ValueError):
            return default

    def set_json(self, key, value):
        self.s.setValue(key, json.dumps(value))
        self.s.sync()


# ════════════════════════════════════════════════════════════════════════
#  TRAYECTORIAS: ORDEN DE CORTE Y G-CODE
# ════════════════════════════════════════════════════════════════════════
def transform_poly(T, poly):
    x, y = poly[:, 0], poly[:, 1]
    nx = T.m11() * x + T.m21() * y + T.m31()
    ny = T.m12() * x + T.m22() * y + T.m32()
    return np.column_stack([nx, ny])


def optimize_order(polys, start=(0.0, 0.0)):
    """Interiores primero (para que la pieza no se mueva al soltarse)
    y luego vecino más cercano. Los cerrados empiezan en su punto más cercano."""
    n = len(polys)
    if n == 0:
        return []
    closed = np.array([np.hypot(*(p[0] - p[-1])) < 0.02 for p in polys])
    bb = np.array([[p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max()]
                   for p in polys])
    # profundidad = cuántos contornos cerrados contienen (por caja) a este
    depth = np.zeros(n, dtype=int)
    cb = bb[closed]
    if len(cb):
        area_c = (cb[:, 2] - cb[:, 0]) * (cb[:, 3] - cb[:, 1])
        for i in range(n):
            a_i = (bb[i, 2] - bb[i, 0]) * (bb[i, 3] - bb[i, 1])
            inside = ((cb[:, 0] <= bb[i, 0] + 1e-6) & (cb[:, 1] <= bb[i, 1] + 1e-6) &
                      (cb[:, 2] >= bb[i, 2] - 1e-6) & (cb[:, 3] >= bb[i, 3] - 1e-6) &
                      (area_c > a_i + 1e-6))
            depth[i] = int(inside.sum())

    pos = np.array(start, dtype=float)
    result = []
    for d in sorted(set(depth.tolist()), reverse=True):
        remaining = [i for i in range(n) if depth[i] == d]
        while remaining:
            best, best_d, best_mode = None, 1e18, None
            for i in remaining:
                p = polys[i]
                if closed[i]:
                    dists = np.hypot(p[:-1, 0] - pos[0], p[:-1, 1] - pos[1])
                    k = int(dists.argmin())
                    if dists[k] < best_d:
                        best, best_d, best_mode = i, dists[k], ("rot", k)
                else:
                    d0 = np.hypot(*(p[0] - pos))
                    d1 = np.hypot(*(p[-1] - pos))
                    if d0 < best_d:
                        best, best_d, best_mode = i, d0, ("fwd", 0)
                    if d1 < best_d:
                        best, best_d, best_mode = i, d1, ("rev", 0)
            p = polys[best]
            if best_mode[0] == "rot" and best_mode[1] > 0:
                k = best_mode[1]
                body = np.vstack([p[k:-1], p[:k]])
                p = np.vstack([body, body[:1]])
            elif best_mode[0] == "rev":
                p = p[::-1]
            result.append(p)
            pos = p[-1]
            remaining.remove(best)
    return result


# ── Imágenes (grabado raster) ───────────────────────────────────────────
IMAGE_EXTS = (".png", ".jpg", ".jpeg", ".bmp", ".gif", ".tif", ".tiff", ".webp")
IMAGE_MODES = [("floyd", "Dithering Floyd-Steinberg"),
               ("bayer", "Dithering ordenado (Bayer)"),
               ("gris", "Escala de grises (potencia variable)"),
               ("umbral", "Umbral (blanco y negro)")]


@dataclass
class ImageSettings:
    enabled: bool = True
    mode: str = "floyd"
    speed: int = 3000        # mm/min
    pmax: float = 60.0       # %
    pmin: float = 0.0        # % (solo escala de grises)
    interval: float = 0.1    # mm entre líneas (0.1 = 10 líneas/mm ≈ 254 DPI)
    passes: int = 1
    brightness: int = 0      # -100..100
    contrast: int = 0        # -100..100
    threshold: int = 128     # 0..255 (modo umbral)
    invert: bool = False
    bidir: bool = True
    overscan: float = 2.5    # mm


def load_image(path):
    """Devuelve (imagen PIL en escala de grises, ancho sugerido en mm)."""
    from PIL import Image
    img = Image.open(path)
    img.load()
    if img.mode in ("RGBA", "LA", "P"):
        img = img.convert("RGBA")
        bg = Image.new("RGBA", img.size, (255, 255, 255, 255))
        img = Image.alpha_composite(bg, img)   # transparente → blanco
    gray = img.convert("L")
    dpi = img.info.get("dpi", (0, 0))[0] if isinstance(img.info.get("dpi"), tuple) else 0
    if dpi and dpi > 30:
        w_mm = gray.width / float(dpi) * 25.4
    else:
        w_mm = gray.width * 0.1
    w_mm = max(5.0, min(w_mm, 150.0))
    return gray, w_mm


_BAYER8 = np.array([[0, 32, 8, 40, 2, 34, 10, 42], [48, 16, 56, 24, 50, 18, 58, 26],
                    [12, 44, 4, 36, 14, 46, 6, 38], [60, 28, 52, 20, 62, 30, 54, 22],
                    [3, 35, 11, 43, 1, 33, 9, 41], [51, 19, 59, 27, 49, 17, 57, 25],
                    [15, 47, 7, 39, 13, 45, 5, 37], [63, 31, 55, 23, 61, 29, 53, 21]]) / 64.0


def process_image(src, w_mm, h_mm, s):
    """Convierte la imagen en una matriz de potencias (%) a la resolución de grabado.
    Fila 0 = parte superior de la imagen. 0 = láser apagado."""
    from PIL import Image, ImageEnhance, ImageOps
    pw = max(1, int(round(w_mm / s.interval)))
    ph = max(1, int(round(h_mm / s.interval)))
    img = src.resize((pw, ph), Image.LANCZOS)
    if s.brightness:
        img = ImageEnhance.Brightness(img).enhance(max(0.0, 1 + s.brightness / 100.0))
    if s.contrast:
        img = ImageEnhance.Contrast(img).enhance(max(0.0, 1 + s.contrast / 100.0))
    if s.invert:
        img = ImageOps.invert(img)
    a = np.asarray(img, dtype=np.float32) / 255.0
    if s.mode == "gris":
        dark = 1.0 - a
        p = np.where(dark > 0.02, s.pmin + (s.pmax - s.pmin) * dark, 0.0)
    elif s.mode == "umbral":
        p = np.where(np.asarray(img) < s.threshold, s.pmax, 0.0)
    elif s.mode == "bayer":
        tile = np.tile(_BAYER8, (ph // 8 + 1, pw // 8 + 1))[:ph, :pw]
        p = np.where(a < tile + 1.0 / 128, s.pmax, 0.0)
    else:  # Floyd-Steinberg (implementado en C dentro de Pillow)
        dither = getattr(Image, "Dither", Image).FLOYDSTEINBERG
        b = np.asarray(img.convert("1", dither=dither))
        p = np.where(b, 0.0, s.pmax)
    return p.astype(np.float32)


# ── Trabajo = lista de operaciones ──────────────────────────────────────
class VectorOp:
    kind = "vector"

    def __init__(self, layer, polys):
        self.layer, self.polys = layer, polys


class RasterOp:
    kind = "raster"

    def __init__(self, s, grid, x0, y0, w, h):
        self.s, self.grid = s, grid
        self.x0, self.y0 = x0, y0                 # esquina inferior izquierda (mm)
        self.dx = w / grid.shape[1]
        self.dy = h / grid.shape[0]
        self.w, self.h = w, h


class Job(list):
    """Lista de operaciones con un resumen de lo que quedó fuera de la cama."""
    outside = 0          # objetos/trazos que salían de la cama
    outside_mode = ""    # "clip" (recortados) o "skip" (omitidos)


def clip_polyline(p, x0, y0, x1, y1, eps=1e-9):
    """Recorta una polilínea al rectángulo [x0,x1]×[y0,y1]. Devuelve los tramos que quedan dentro."""
    xs, ys = p[:, 0], p[:, 1]
    if xs.min() >= x0 - eps and xs.max() <= x1 + eps and ys.min() >= y0 - eps and ys.max() <= y1 + eps:
        return [p]
    if xs.max() < x0 or xs.min() > x1 or ys.max() < y0 or ys.min() > y1:
        return []
    out, cur = [], []
    for k in range(len(p) - 1):
        ax, ay = p[k]
        bx, by = p[k + 1]
        dx, dy = bx - ax, by - ay
        t0, t1, ok = 0.0, 1.0, True
        for pp, qq in ((-dx, ax - x0), (dx, x1 - ax), (-dy, ay - y0), (dy, y1 - ay)):   # Liang–Barsky
            if abs(pp) < 1e-15:
                if qq < 0:
                    ok = False
                    break
            else:
                t = qq / pp
                if pp < 0:
                    t0 = max(t0, t)
                else:
                    t1 = min(t1, t)
                if t0 > t1:
                    ok = False
                    break
        if not ok:
            if len(cur) > 1:
                out.append(np.array(cur))
            cur = []
            continue
        A = (ax + t0 * dx, ay + t0 * dy)
        B = (ax + t1 * dx, ay + t1 * dy)
        if cur and (abs(cur[-1][0] - A[0]) > 1e-7 or abs(cur[-1][1] - A[1]) > 1e-7):
            if len(cur) > 1:
                out.append(np.array(cur))
            cur = []
        if not cur:
            cur = [A]
        cur.append(B)
        if t1 < 1.0:                      # sale del rectángulo en este segmento
            out.append(np.array(cur))
            cur = []
    if len(cur) > 1:
        out.append(np.array(cur))
    # si era cerrada y empieza/termina dentro, une el último tramo con el primero
    if len(out) > 1 and np.allclose(p[0], p[-1]) and np.allclose(out[0][0], out[-1][-1]):
        out[0] = np.vstack([out[-1][:-1], out[0]])
        out.pop()
    return [o for o in out if len(o) > 1 and np.hypot(*np.diff(o, axis=0).T).sum() > 1e-6]


def build_job(items, layers, start=(0.0, 0.0), clip=None, outside="clip"):
    """Primero las imágenes (grabado) y luego las capas vectoriales en su orden.
    clip=(x0, y0, x1, y1): rectángulo de la cama. Lo que sale de él se recorta (outside="clip")
    o se omite el trazo/imagen entero (outside="skip")."""
    job = Job()
    job.outside_mode = outside
    for it in items:
        if getattr(it, "is_image", False) and it.settings.enabled:
            grid = it.processed_grid()
            if grid is not None and grid.any():
                r = it.scene_rect()
                op = RasterOp(it.settings, grid, r.left(), r.top(), r.width(), r.height())
                if clip is not None:
                    op = _clip_raster(op, clip, outside, job)
                if op is not None:
                    job.append(op)
    pos = tuple(start)
    vitems = [i for i in items if not getattr(i, "is_image", False)]
    for lay in layers:
        if not lay.enabled:
            continue
        polys = []
        for it in vitems:
            T = it.sceneTransform()
            for poly in it.layers.get(lay.color, []):
                q = transform_poly(T, poly)
                if clip is not None:
                    parts = clip_polyline(q, *clip)
                    if len(parts) != 1 or parts[0] is not q:          # salía de la cama
                        job.outside += 1
                        if outside == "skip":
                            continue
                    polys.extend(parts)
                else:
                    polys.append(q)
        if polys:
            ordered = optimize_order(polys, pos)
            pos = tuple(ordered[-1][-1])
            job.append(VectorOp(lay, ordered))
    return job


def _clip_raster(op, clip, outside, job, eps=1e-6):
    x0, y0, x1, y1 = clip
    if op.x0 >= x0 - eps and op.y0 >= y0 - eps and op.x0 + op.w <= x1 + eps and op.y0 + op.h <= y1 + eps:
        return op
    job.outside += 1
    if outside == "skip":
        return None
    ny, nx = op.grid.shape
    c0 = int(math.ceil(max(0.0, (x0 - op.x0) / op.dx) - 1e-9))
    c1 = int(math.floor(min(nx, (x1 - op.x0) / op.dx) + 1e-9))
    # la fila 0 de la grilla es la de arriba (y máx.)
    top = op.y0 + op.h
    r0 = int(math.ceil(max(0.0, (top - y1) / op.dy) - 1e-9))
    r1 = int(math.floor(min(ny, (top - y0) / op.dy) + 1e-9))
    if c1 <= c0 or r1 <= r0:
        return None
    g = op.grid[r0:r1, c0:c1]
    if not g.any():
        return None
    w, h = (c1 - c0) * op.dx, (r1 - r0) * op.dy
    return RasterOp(op.s, np.ascontiguousarray(g), op.x0 + c0 * op.dx, top - r1 * op.dy, w, h)


def translate_job(job, dx, dy):
    """Copia del trabajo desplazada (dx, dy): de coordenadas del lienzo a las de una cama."""
    out = Job()
    out.outside = getattr(job, "outside", 0)
    out.outside_mode = getattr(job, "outside_mode", "")
    for op in job:
        if op.kind == "vector":
            out.append(VectorOp(op.layer, [p + [dx, dy] for p in op.polys]))
        else:
            out.append(RasterOp(op.s, op.grid, op.x0 + dx, op.y0 + dy, op.w, op.h))
    return out


def job_bounds(job):
    mins, maxs = [], []
    for op in job:
        if op.kind == "vector":
            pts = np.vstack(op.polys)
            mins.append(pts.min(axis=0)); maxs.append(pts.max(axis=0))
        else:
            mins.append(np.array([op.x0, op.y0])); maxs.append(np.array([op.x0 + op.w, op.y0 + op.h]))
    return np.min(mins, axis=0), np.max(maxs, axis=0)


def _raster_rows(op):
    """Filas con algo que grabar: (fila, col_inicio, col_fin)."""
    for r in range(op.grid.shape[0]):
        nz = np.flatnonzero(op.grid[r])
        if len(nz):
            yield r, int(nz[0]), int(nz[-1]) + 1


def estimate_time(job, rapid, offset=(0, 0)):
    """Tiempo aproximado en segundos (sin contar aceleraciones)."""
    t = 0.0
    pos = np.array(offset, dtype=float)
    for op in job:
        if op.kind == "vector":
            for _ in range(op.layer.passes):
                for p in op.polys:
                    t += np.hypot(*(p[0] - pos)) / rapid * 60
                    t += np.hypot(*np.diff(p, axis=0).T).sum() / max(op.layer.speed, 1) * 60
                    pos = p[-1]
        else:
            s = op.s
            rows = list(_raster_rows(op))
            line = sum((b - a) * op.dx + 2 * s.overscan for _, a, b in rows)
            if not s.bidir:
                line *= 2   # regreso en vacío
            t += s.passes * (line / max(s.speed, 1) * 60 + len(rows) * 0.05)
    return t


def _vector_gcode(op, smax, ox, oy):
    lay = op.layer
    S = int(round(max(0.0, min(100.0, lay.power)) / 100.0 * smax))
    g = [f"; Layer {lay.color.lstrip('#')} @ {lay.speed} mm/min, {lay.power:g}% power, {lay.passes} pass"]
    for n in range(lay.passes):
        if lay.passes > 1:
            g.append(f"; Pass {n + 1} of {lay.passes}")
        for p in op.polys:
            g.append(f"G0 X{p[0, 0] + ox:.3f} Y{p[0, 1] + oy:.3f}")
            g.append(f"G1 X{p[1, 0] + ox:.3f} Y{p[1, 1] + oy:.3f} S{S} F{lay.speed}")
            g.extend(f"G1 X{x + ox:.3f} Y{y + oy:.3f}" for x, y in p[2:])
    return g


def _raster_gcode(op, smax, ox, oy):
    s = op.s
    H, W = op.grid.shape
    S = np.rint(np.clip(op.grid, 0, 100) / 100.0 * smax).astype(int)
    g = [f"; Image {W}x{H} px, {op.w:.1f}x{op.h:.1f} mm, mode {s.mode} @ {s.speed} mm/min, "
         f"{s.pmax:g}% power, interval {s.interval} mm"]
    x0 = op.x0 + ox
    for n in range(s.passes):
        direction = 1
        for r, a, b in _raster_rows(op):
            y = op.y0 + oy + (H - 1 - r + 0.5) * op.dy
            seg = S[r, a:b]
            cuts = np.flatnonzero(np.diff(seg)) + 1
            starts = np.concatenate(([0], cuts))
            ends = np.concatenate((cuts, [len(seg)]))
            xa, xb = x0 + a * op.dx, x0 + b * op.dx
            if direction > 0:
                g.append(f"G0 X{xa - s.overscan:.2f} Y{y:.3f}")
                g.append(f"G1 X{xa:.2f} S0 F{s.speed}")
                for st, en in zip(starts, ends):
                    g.append(f"G1 X{x0 + (a + en) * op.dx:.2f} S{seg[st]}")
                g.append(f"G1 X{xb + s.overscan:.2f} S0")
            else:
                g.append(f"G0 X{xb + s.overscan:.2f} Y{y:.3f}")
                g.append(f"G1 X{xb:.2f} S0 F{s.speed}")
                for st, en in zip(starts[::-1], ends[::-1]):
                    g.append(f"G1 X{x0 + (a + st) * op.dx:.2f} S{seg[st]}")
                g.append(f"G1 X{xa - s.overscan:.2f} S0")
            if s.bidir:
                direction = -direction
    return g


def _num(v):
    return f"{v:.2f}".rstrip("0").rstrip(".") if abs(v) >= 0.005 else "0"


def generate_gcode(job, smax, offset=(0.0, 0.0), home=(0.0, 0.0)):
    """G-code para GRBL en modo láser ($32=1) con M4 (potencia dinámica).

    La cabecera sigue el formato de LightBurn. La línea '; Bounds:' es la que lee el
    firmware de la Creality Falcon al trabajar desde la tarjeta: con ella el primer
    pulso del botón hace el encuadre y el segundo inicia el trabajo.
    Los comentarios van siempre en su propia línea (nunca al final de un comando)."""
    ox, oy = offset
    mn, mx = job_bounds(job)
    g = [f"; {APP_NAME} {APP_VERSION}",
         "; GRBL device profile, absolute coords",
         f"; Bounds: X{_num(mn[0] + ox)} Y{_num(mn[1] + oy)} to X{_num(mx[0] + ox)} Y{_num(mx[1] + oy)}",
         "G00 G17 G40 G21 G54",
         "G90",
         "M4"]
    for op in job:
        g += _vector_gcode(op, smax, ox, oy) if op.kind == "vector" else _raster_gcode(op, smax, ox, oy)
    g += ["M5", f"G0 X{_num(home[0])} Y{_num(home[1])}", "M2"]
    return g


def frame_gcode(mn, mx, offset=(0.0, 0.0), speed=3000):
    """Recorre el rectángulo del trabajo con el láser APAGADO."""
    ox, oy = offset
    x0, y0, x1, y1 = mn[0] + ox, mn[1] + oy, mx[0] + ox, mx[1] + oy
    return ["G21", "G90", "M5",
            f"G0 X{x0:.3f} Y{y0:.3f}",
            f"G1 X{x1:.3f} Y{y0:.3f} F{speed}",
            f"G1 X{x1:.3f} Y{y1:.3f}",
            f"G1 X{x0:.3f} Y{y1:.3f}",
            f"G1 X{x0:.3f} Y{y0:.3f}"]


# ════════════════════════════════════════════════════════════════════════
#  FORMAS Y TEXTO (herramientas de dibujo)
# ════════════════════════════════════════════════════════════════════════
def shape_polys(kind, x0, y0, x1, y1, sides=6):
    """Polilíneas (mm) de una forma definida por dos esquinas."""
    if kind == "line":
        return [np.array([[x0, y0], [x1, y1]], dtype=float)]
    xa, xb = sorted((x0, x1))
    ya, yb = sorted((y0, y1))
    if kind == "rect":
        return [np.array([[xa, ya], [xb, ya], [xb, yb], [xa, yb], [xa, ya]], dtype=float)]
    cx, cy, rx, ry = (xa + xb) / 2, (ya + yb) / 2, (xb - xa) / 2, (yb - ya) / 2
    if kind == "ellipse":
        perim = math.pi * (3 * (rx + ry) - math.sqrt(max((3 * rx + ry) * (rx + 3 * ry), 0)))
        n = max(32, int(perim / CURVE_STEP_MM))
        t = np.linspace(0, 2 * np.pi, n + 1)
    else:  # polígono regular, con un vértice arriba
        t = np.pi / 2 + np.linspace(0, 2 * np.pi, sides + 1)
    pts = np.column_stack([cx + rx * np.cos(t), cy + ry * np.sin(t)])
    pts[-1] = pts[0]
    return [pts]


def text_to_polys(text, family="Sans Serif", height_mm=10.0, bold=False, italic=False):
    """Convierte texto en contornos (mm). height_mm = altura de las mayúsculas."""
    font = QtGui.QFont(family)
    font.setPointSizeF(200)
    font.setBold(bold)
    font.setItalic(italic)
    fm = QtGui.QFontMetricsF(font)
    path = QtGui.QPainterPath()
    y = 0.0
    for line in text.split("\n"):
        path.addText(0, y, font, line)
        y += fm.lineSpacing()
    k = height_mm / max(fm.capHeight(), 1e-6)
    polys = []
    for poly in path.toSubpathPolygons():
        a = np.array([[p.x(), -p.y()] for p in poly], dtype=float) * k
        if len(a) > 1:
            if np.hypot(*(a[0] - a[-1])) > 1e-6:
                a = np.vstack([a, a[:1]])
            a = _clean(a)
            if len(a) > 1:
                polys.append(a)
    return polys


# ════════════════════════════════════════════════════════════════════════
#  COMUNICACIÓN CON GRBL (hilo aparte, protocolo de conteo de caracteres)
# ════════════════════════════════════════════════════════════════════════
class GrblLink(QtCore.QThread):
    sig_log = pyqtSignal(str)
    sig_status = pyqtSignal(dict)
    sig_progress = pyqtSignal(int, int)
    sig_connected = pyqtSignal(bool)
    sig_setting = pyqtSignal(int, str)
    sig_job_done = pyqtSignal(bool)

    RX_BUFFER = 127  # GRBL tiene 128 bytes de búfer serial

    def __init__(self, port, baud):
        super().__init__()
        self.port, self.baud = port, baud
        self._quit = False
        self._lock = threading.Lock()
        self._pending = deque()     # (línea, es_trabajo)
        self._inflight = deque()    # (bytes, es_trabajo, línea)
        self._inflight_bytes = 0
        self._rt = queue.Queue()    # comandos de tiempo real
        self._reset_at = None
        self.job_total = 0
        self.job_acked = 0
        self.in_job = False
        self.wco = (0.0, 0.0, 0.0)

    # ── API llamada desde la interfaz ──
    def send_line(self, line):
        with self._lock:
            self._pending.append((line.strip(), False))

    def send_lines(self, lines):
        with self._lock:
            for l in lines:
                l = l.split(";")[0].strip()
                if l:
                    self._pending.append((l, False))

    def start_job(self, lines):
        clean = [l.split(";")[0].strip() for l in lines]
        clean = [l for l in clean if l]
        with self._lock:
            self._pending.extend((l, True) for l in clean)
            self.job_total = len(clean)
            self.job_acked = 0
            self.in_job = True
        self.sig_progress.emit(0, self.job_total)

    def realtime(self, b):
        self._rt.put(b)

    def pause(self):
        self.realtime(b"!")

    def resume(self):
        self.realtime(b"~")

    def stop_job(self):
        """Retención de avance y luego reset suave: detiene el láser en seco."""
        with self._lock:
            self._pending.clear()
        self.realtime(b"!")
        self._reset_at = time.time() + 0.3

    def close_link(self):
        self._quit = True

    # ── hilo ──
    def run(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.02)
        except Exception as e:
            self.sig_log.emit(f"✖ No se pudo abrir {self.port}: {e}")
            self.sig_connected.emit(False)
            return
        self.sig_connected.emit(True)
        self.sig_log.emit(f"✔ Conectado a {self.port} @ {self.baud}")
        time.sleep(1.5)            # GRBL se reinicia al abrir el puerto
        ser.write(b"\r\n\r\n")
        time.sleep(0.2)
        self.send_line("$$")       # leer configuración ($30, $32...)
        buf = b""
        last_poll = 0.0
        try:
            while not self._quit:
                while not self._rt.empty():
                    ser.write(self._rt.get())
                if self._reset_at and time.time() >= self._reset_at:
                    ser.write(b"\x18")
                    self._reset_at = None
                now = time.time()
                if now - last_poll > 0.25:
                    ser.write(b"?")
                    last_poll = now
                self._fill(ser)
                data = ser.read(512)
                if data:
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        self._handle(line.decode("ascii", "ignore").strip())
        except Exception as e:
            self.sig_log.emit(f"✖ Error de comunicación: {e}")
        finally:
            try:
                ser.write(b"!")
                ser.write(b"\x18")   # al desconectar, el láser queda apagado
                ser.close()
            except Exception:
                pass
            if self.in_job:
                self.in_job = False
                self.sig_job_done.emit(False)
            self.sig_connected.emit(False)
            self.sig_log.emit("Desconectado.")

    def _fill(self, ser):
        with self._lock:
            while self._pending:
                line, is_job = self._pending[0]
                n = len(line) + 1
                if self._inflight_bytes + n > self.RX_BUFFER:
                    break
                ser.write((line + "\n").encode("ascii", "ignore"))
                self._pending.popleft()
                self._inflight.append((n, is_job, line))
                self._inflight_bytes += n
                if not is_job:
                    self.sig_log.emit("» " + line)

    def _handle(self, line):
        if not line:
            return
        if line.startswith("<"):
            self._parse_status(line)
            return
        if line == "ok" or line.startswith("error"):
            with self._lock:
                if self._inflight:
                    n, is_job, sent = self._inflight.popleft()
                    self._inflight_bytes -= n
                else:
                    is_job, sent = False, ""
            if line.startswith("error"):
                self.sig_log.emit(f"✖ {line}  ← {sent}")
            if is_job:
                self.job_acked += 1
                if self.job_acked % 20 == 0 or self.job_acked == self.job_total:
                    self.sig_progress.emit(self.job_acked, self.job_total)
                if self.job_acked >= self.job_total and self.in_job:
                    self.in_job = False
                    self.sig_job_done.emit(True)
            return
        if line.startswith("Grbl") or line.startswith("[MSG:Reset"):
            with self._lock:
                self._pending.clear()
                self._inflight.clear()
                self._inflight_bytes = 0
            if self.in_job:
                self.in_job = False
                self.sig_job_done.emit(False)
        m = re.match(r"^\$(\d+)=(.+)$", line)
        if m:
            self.sig_setting.emit(int(m.group(1)), m.group(2).strip())
        self.sig_log.emit(line)

    def _parse_status(self, line):
        parts = line.strip("<>").split("|")
        st = {"state": parts[0]}
        mpos = wpos = None
        for p in parts[1:]:
            if ":" not in p:
                continue
            k, v = p.split(":", 1)
            vals = [float(x) for x in v.split(",") if x]
            if k == "MPos":
                mpos = vals
            elif k == "WPos":
                wpos = vals
            elif k == "WCO":
                self.wco = tuple(vals + [0, 0, 0])[:3]
            elif k == "FS" and vals:
                st["feed"] = vals[0]
                st["spindle"] = vals[1] if len(vals) > 1 else 0
        if wpos is None and mpos is not None:
            wpos = [mpos[i] - self.wco[i] for i in range(min(3, len(mpos)))]
        if mpos is None and wpos is not None:
            mpos = [wpos[i] + self.wco[i] for i in range(min(3, len(wpos)))]
        st["wpos"] = wpos or [0, 0, 0]
        st["mpos"] = mpos or [0, 0, 0]
        self.sig_status.emit(st)


# ════════════════════════════════════════════════════════════════════════
#  PROYECTO (.cutcam = JSON con todas las camas, imágenes en PNG base64)
# ════════════════════════════════════════════════════════════════════════
PROJECT_EXT = ".cutcam"
PROJECT_EXTS = (".cutcam", ".laserpy")      # se siguen abriendo los proyectos de LaserPy


def _img_to_b64(img):
    import base64
    import io
    buf = io.BytesIO()
    img.save(buf, "PNG")
    return base64.b64encode(buf.getvalue()).decode("ascii")


def _img_from_b64(txt):
    import base64
    import io
    from PIL import Image
    im = Image.open(io.BytesIO(base64.b64decode(txt)))
    im.load()
    return im.convert("L")


def project_to_dict(plates, active, profiles, machines):
    """profiles: {id_máquina: {color: Layer}};  machines: {id_máquina: dict de la máquina}."""
    out = []
    for p in plates:
        st = p["state"] or dict(items=[], layers=[])
        items = []
        for t in st["items"]:
            kind, name, data, w, extra, pos, (sx, sy), z = t[:8]
            base = dict(kind=kind, name=name, pos=list(pos), scale=[sx, sy], z=z,
                        locked=bool(t[8]) if len(t) > 8 else False)
            if kind == "i":
                base.update(image=_img_to_b64(data), width=w, settings=dict(extra.__dict__))
            else:
                base.update(shapes=[[c, [q.tolist() for q in polys]] for c, polys in data],
                            hidden=sorted(extra))
            items.append(base)
        beds = []
        for b in p["beds"]:
            m = machines[b["machine"]]
            beds.append(dict(name=b["name"], ox=b["ox"], oy=b["oy"], cut=bool(b.get("cut")),
                             machine=dict(id=m["id"], name=m["name"], bed_w=m["bed_w"], bed_h=m["bed_h"])))
        out.append(dict(name=p["name"], items=items, beds=beds, active_bed=p.get("bed_i", 0),
                        layers=[dict(color=l.color, enabled=l.enabled, show=l.show) for l in st["layers"]]))
    mparams = {}
    for p in out:
        used = {l["color"] for l in p["layers"]}
        for b in p["beds"]:
            mid = b["machine"]["id"]
            d = mparams.setdefault(mid, {})
            for c, l in profiles[mid].items():
                if c in used:
                    d[c] = dict(speed=l.speed, power=l.power, passes=l.passes, name=l.name)
    return dict(format="cutcam-project", version=3, app_version=APP_VERSION,
                machine_params=mparams, active_plate=active, plates=out)


def project_from_dict(d):
    if d.get("format") not in ("cutcam-project", "laserpy-project"):
        raise ValueError("El archivo no es un proyecto de CutCAM.")
    plates = []
    for p in d["plates"]:
        items = []
        for it in p["items"]:
            pos, sc, z = tuple(it["pos"]), tuple(it["scale"]), it.get("z", 0)
            if it["kind"] == "i":
                s = ImageSettings()
                for k, v in it.get("settings", {}).items():
                    if hasattr(s, k):
                        setattr(s, k, type(getattr(s, k))(v))
                items.append(("i", it["name"], _img_from_b64(it["image"]), float(it["width"]), s,
                              pos, sc, z, bool(it.get("locked", False))))
            else:
                shapes = [(c, [np.array(q, dtype=float) for q in polys]) for c, polys in it["shapes"]]
                items.append(("v", it["name"], shapes, None, set(it.get("hidden", [])), pos, sc, z,
                              bool(it.get("locked", False))))
        layers = [Layer(l["color"], bool(l.get("enabled", True)), show=bool(l.get("show", True)))
                  for l in p["layers"]]
        if "beds" in p:                                          # versión 3
            beds = [dict(name=b["name"], ox=float(b.get("ox", 0)), oy=float(b.get("oy", 0)),
                         cut=bool(b.get("cut", False)), machine=b.get("machine", {})) for b in p["beds"]]
        else:                                                    # versiones 1 y 2: una cama por pestaña
            beds = [dict(name="Cama 1", ox=0.0, oy=0.0, cut=False,
                         machine=p.get("machine") or d.get("machine", {}))]
        plates.append(dict(name=p["name"], state=dict(items=items, layers=layers, sig=None),
                           beds=beds, bed_i=int(p.get("active_bed", 0))))
    if not plates:
        raise ValueError("El proyecto no tiene hojas.")

    def conv(dd):
        return {c: dict(speed=int(v["speed"]), power=float(v["power"]), passes=int(v["passes"]),
                        name=str(v.get("name", ""))) for c, v in dd.items()}
    if "machine_params" in d:                                   # versión 2: por máquina
        mparams = {mid: conv(v) for mid, v in d["machine_params"].items()}
    else:                                                       # versión 1: una sola máquina
        mid = d.get("machine", {}).get("id", "")
        mparams = {mid: conv(d.get("layer_params", {}))}
    active = min(max(int(d.get("active_plate", 0)), 0), len(plates) - 1)
    return plates, active, mparams


# ════════════════════════════════════════════════════════════════════════
#  LIENZO
# ════════════════════════════════════════════════════════════════════════
def set_item_locked(it, locked):
    """Un objeto bloqueado no se puede mover, borrar, transformar ni cambiar de capa."""
    it.locked = bool(locked)
    it.setFlag(QtWidgets.QGraphicsItem.ItemIsMovable, not it.locked)
    it.update()


class DesignItem(QtWidgets.QGraphicsItem):
    """Objeto vectorial: una o varias formas [(color, [polilíneas])].
    Coordenadas locales en mm con Y hacia arriba."""
    dark = False        # modo oscuro: los trazos negros se dibujan claros (solo en pantalla)
    invisible = set()   # colores ocultos con "Mostrar" desactivado (ni se ven ni se pueden elegir)
    pick_width = 1.0    # ancho (mm) de la zona sensible al clic; lo ajusta el lienzo según el zoom

    def __init__(self, name, shapes):
        super().__init__()
        self.name = name
        self.hidden_colors = set()
        self.on_change = None
        self.locked = False
        if isinstance(shapes, dict):                       # compatibilidad: {color: [polys]}
            shapes = [(c, list(p)) for c, p in shapes.items()]
        self.set_shapes(shapes)
        self.setFlags(QtWidgets.QGraphicsItem.ItemIsMovable |
                      QtWidgets.QGraphicsItem.ItemIsSelectable |
                      QtWidgets.QGraphicsItem.ItemSendsGeometryChanges)

    # ── datos ──
    @property
    def layers(self):
        d = {}
        for c, polys in self.shapes:
            d.setdefault(c, []).extend(polys)
        return d

    def set_shapes(self, shapes):
        self.prepareGeometryChange()
        self.shapes = [(c, list(p)) for c, p in shapes if p]
        self.paths = {}
        rect = QtCore.QRectF()
        for color, polys in self.layers.items():
            pp = QtGui.QPainterPath()
            for poly in polys:
                pp.moveTo(poly[0, 0], poly[0, 1])
                for x, y in poly[1:]:
                    pp.lineTo(x, y)
            self.paths[color] = pp
            rect = rect.united(pp.boundingRect())
        self.rect = rect
        self._shape_cache = None
        self.setTransformOriginPoint(rect.center())
        self.update()

    def set_layers(self, layers):          # compatibilidad
        self.set_shapes([(c, p) for c, p in layers.items()])

    def recolor(self, color):
        self.set_shapes([(color, polys) for _, polys in self.shapes])
        self.hidden_colors.clear()

    def refresh_visibility(self):
        """Oculta el objeto si todos sus colores están ocultos."""
        self.prepareGeometryChange()
        self._shape_cache = None
        vis = any(c not in DesignItem.invisible for c in self.paths)
        if not vis and self.isSelected():
            self.setSelected(False)
        self.setVisible(vis)
        self.update()

    def scene_shapes(self):
        """Formas en coordenadas de la cama (con la transformación aplicada)."""
        T = self.sceneTransform()
        return [(c, [transform_poly(T, p) for p in polys]) for c, polys in self.shapes]

    def n_polys(self):
        return sum(len(p) for _, p in self.shapes)

    # ── geometría ──
    def boundingRect(self):
        return self.rect.adjusted(-1, -1, 1, 1)

    def scene_rect(self):
        return self.mapRectToScene(self.rect)

    def shape(self):
        """Zona de clic = el propio trazo (no el rectángulo), para poder elegir trazos sueltos."""
        t = self.transform()
        k = max(abs(t.m11()), abs(t.m22()), 1e-6)
        w = DesignItem.pick_width / k
        key = (round(w, 6), frozenset(DesignItem.invisible))
        if self._shape_cache is None or self._shape_cache[0] != key:
            full = QtGui.QPainterPath()
            for c, pp in self.paths.items():
                if c not in DesignItem.invisible:
                    full.addPath(pp)
            st = QtGui.QPainterPathStroker()
            st.setWidth(w)
            self._shape_cache = (key, st.createStroke(full))
        return self._shape_cache[1]

    def apply_affine(self, M, c):
        """Aplica la matriz 2×2 M (rotación/simetría) alrededor del punto c de la cama
        y la incorpora a la geometría (el objeto queda sin transformación de escala)."""
        c = np.asarray(c, dtype=float)
        sh = [(col, [(p - c) @ M.T + c for p in polys]) for col, polys in self.scene_shapes()]
        mn = np.vstack([p for _, ps in sh for p in ps]).min(axis=0)
        self.set_shapes([(col, [p - mn for p in ps]) for col, ps in sh])
        self.setTransform(QtGui.QTransform())
        self.setPos(mn[0], mn[1])
        if self.on_change:
            self.on_change()

    def rotate90(self):
        """Gira 90° antihorario conservando la esquina inferior izquierda en la cama."""
        r0 = self.scene_rect()
        rot = [(c, [np.column_stack([-p[:, 1], p[:, 0]]) for p in ps]) for c, ps in self.shapes]
        self.set_shapes(_normalize_shapes(rot))
        t = self.transform()
        self.setTransform(QtGui.QTransform.fromScale(t.m22(), t.m11()))
        r1 = self.scene_rect()
        self.moveBy(r0.left() - r1.left(), r0.top() - r1.top())
        if self.on_change:
            self.on_change()

    # ── dibujo ──
    def paint(self, painter, option, widget=None):
        sel = self.isSelected()
        for color, pp in self.paths.items():
            if color in DesignItem.invisible:
                continue
            qc = QtGui.QColor(color)
            if DesignItem.dark and qc.lightness() < 70:
                qc = QtGui.QColor("#e8e8e8")
            pen = QtGui.QPen(qc)
            pen.setCosmetic(True)
            pen.setWidthF(2.2 if sel else 1.3)
            if color in self.hidden_colors:
                pen.setStyle(Qt.DotLine)
            painter.setPen(pen)
            painter.setBrush(Qt.NoBrush)
            painter.drawPath(pp)
            if sel:   # trazo seleccionado: línea discontinua encima
                hp = QtGui.QPen(QtGui.QColor("#ffffff" if DesignItem.dark else "#1e88e5"))
                hp.setCosmetic(True)
                hp.setWidthF(1.0)
                hp.setStyle(Qt.DashLine)
                painter.setPen(hp)
                painter.drawPath(pp)

    def itemChange(self, change, value):
        if change == QtWidgets.QGraphicsItem.ItemTransformHasChanged:
            self._shape_cache = None
        if change in (QtWidgets.QGraphicsItem.ItemPositionHasChanged,
                      QtWidgets.QGraphicsItem.ItemScaleHasChanged,
                      QtWidgets.QGraphicsItem.ItemRotationHasChanged,
                      QtWidgets.QGraphicsItem.ItemTransformHasChanged):
            if self.on_change:
                self.on_change()
        return super().itemChange(change, value)


# ════════════════════════════════════════════════════════════════════════
#  CORTE DE TRAZOS (tijeras / cuchilla)
# ════════════════════════════════════════════════════════════════════════
def _is_closed(p):
    return len(p) > 2 and np.hypot(*(p[0] - p[-1])) < 0.02


def _point_at(poly, s):
    i = int(min(max(math.floor(s), 0), len(poly) - 2))
    t = s - i
    return poly[i] + (poly[i + 1] - poly[i]) * t


def _sub(poly, s0, s1):
    """Tramo de la polilínea entre los parámetros s0 < s1 (s = índice de segmento + t)."""
    pts = [_point_at(poly, s0)]
    k0 = math.floor(s0) + 1
    k1 = math.ceil(s1) - 1
    for k in range(k0, k1 + 1):
        if s0 + 1e-9 < k < s1 - 1e-9:
            pts.append(poly[k])
    pts.append(_point_at(poly, s1))
    return np.array(pts, dtype=float)


def split_poly(poly, params):
    """Corta una polilínea en los parámetros dados. Devuelve la lista de tramos."""
    n = len(poly)
    end = n - 1.0
    ps = sorted(set(round(min(max(p, 0.0), end), 9) for p in params))
    closed = _is_closed(poly)
    pieces = []
    if not closed:
        cuts = [0.0] + [p for p in ps if 1e-6 < p < end - 1e-6] + [end]
        for a, b in zip(cuts[:-1], cuts[1:]):
            if b - a > 1e-6:
                pieces.append(_sub(poly, a, b))
    else:
        ps = [p % end for p in ps]
        ps = sorted(set(round(p, 9) for p in ps))
        if not ps:
            return [poly]
        for a, b in zip(ps[:-1], ps[1:]):
            if b - a > 1e-6:
                pieces.append(_sub(poly, a, b))
        # tramo que da la vuelta: del último corte al final + del inicio al primer corte
        last, first = ps[-1], ps[0]
        wrap = []
        if end - last > 1e-6:
            wrap.append(_sub(poly, last, end))
        if first > 1e-6:
            wrap.append(_sub(poly, 0.0, first)[1:] if wrap else _sub(poly, 0.0, first))
        if wrap:
            pieces.append(np.vstack(wrap))
    return [_clean(p) for p in pieces if len(_clean(p)) > 1]


def nearest_on_poly(poly, pt):
    """(distancia, parámetro s) del punto de la polilínea más cercano a pt."""
    a, b = poly[:-1], poly[1:]
    d = b - a
    L2 = (d ** 2).sum(axis=1)
    t = np.clip(((pt - a) * d).sum(axis=1) / np.where(L2 > 0, L2, 1), 0, 1)
    proj = a + d * t[:, None]
    dist = np.hypot(*(proj - pt).T)
    i = int(dist.argmin())
    return float(dist[i]), i + float(t[i])


def segment_hits(poly, p0, p1):
    """Parámetros s donde la polilínea cruza el segmento p0-p1."""
    a, b = poly[:-1], poly[1:]
    r = b - a
    q = np.asarray(p1, float) - np.asarray(p0, float)
    den = r[:, 0] * q[1] - r[:, 1] * q[0]
    ok = np.abs(den) > 1e-12
    w = np.asarray(p0, float) - a
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (w[:, 0] * q[1] - w[:, 1] * q[0]) / den
        u = (w[:, 0] * r[:, 1] - w[:, 1] * r[:, 0]) / den
    m = ok & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
    idx = np.flatnonzero(m)
    return [float(i + t[i]) for i in idx]


class ImageItem(QtWidgets.QGraphicsItem):
    """Imagen para grabar. Se muestra ya procesada (como quedará grabada)."""
    is_image = True

    def __init__(self, name, gray, w_mm, settings=None):
        super().__init__()
        self.name = name
        self.src = gray
        self.settings = settings or ImageSettings()
        self.on_change = None
        self.locked = False
        self._grid = None
        self._qimg = None
        self.dirty = True
        self._set_rect(w_mm, w_mm * gray.height / gray.width)
        self.setFlags(QtWidgets.QGraphicsItem.ItemIsMovable |
                      QtWidgets.QGraphicsItem.ItemIsSelectable |
                      QtWidgets.QGraphicsItem.ItemSendsGeometryChanges)
        self.refresh()

    def _set_rect(self, w, h):
        self.prepareGeometryChange()
        self.rect = QtCore.QRectF(0, 0, w, h)
        self.setTransformOriginPoint(QtCore.QPointF(0, 0))

    def boundingRect(self):
        return self.rect.adjusted(-1, -1, 1, 1)

    def scene_rect(self):
        return self.mapRectToScene(self.rect)

    def phys_size(self):
        r = self.scene_rect()
        return r.width(), r.height()

    def rotate90(self):
        from PIL import Image
        r0 = self.scene_rect()
        self.src = self.src.transpose(getattr(Image, "Transpose", Image).ROTATE_90)
        self._set_rect(self.rect.height(), self.rect.width())
        t = self.transform()
        self.setTransform(QtGui.QTransform.fromScale(t.m22(), t.m11()))
        r1 = self.scene_rect()
        self.moveBy(r0.left() - r1.left(), r0.top() - r1.top())
        self.dirty = True
        self.refresh()

    def rotate_about(self, angle, c):
        """Gira la imagen 'angle' grados (antihorario) alrededor del punto c de la cama."""
        from PIL import Image
        a = angle % 360
        r0 = self.scene_rect()
        p = np.array([r0.center().x(), r0.center().y()])
        if abs(a % 90) < 1e-9:
            for _ in range(int(round(a / 90)) % 4):
                self.rotate90()
        else:
            w, h = r0.width(), r0.height()
            k = max(self.src.width / max(w, 1e-6), self.src.height / max(h, 1e-6))   # px por mm
            img = self.src.resize((max(1, int(round(w * k))), max(1, int(round(h * k)))), Image.LANCZOS)
            img = img.rotate(a, resample=Image.BICUBIC, expand=True, fillcolor=255)
            self.src = img
            self._set_rect(img.width / k, img.height / k)
            self.setTransform(QtGui.QTransform())
        t = math.radians(angle)
        R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
        q = (p - c) @ R.T + c
        r1 = self.scene_rect()
        self.moveBy(q[0] - r1.center().x(), q[1] - r1.center().y())
        self.dirty = True
        self.refresh()
        if self.on_change:
            self.on_change()

    def mirror(self, horizontal, c):
        """Simetría horizontal (espejo izquierda-derecha) o vertical, respecto al punto c."""
        from PIL import Image
        T = getattr(Image, "Transpose", Image)
        self.src = self.src.transpose(T.FLIP_LEFT_RIGHT if horizontal else T.FLIP_TOP_BOTTOM)
        r = self.scene_rect()
        if horizontal:
            self.moveBy(2 * c[0] - 2 * r.center().x(), 0)
        else:
            self.moveBy(0, 2 * c[1] - 2 * r.center().y())
        self.dirty = True
        self.refresh()
        if self.on_change:
            self.on_change()

    def refresh(self):
        """Reprocesa la imagen con los ajustes y el tamaño actuales."""
        w, h = self.phys_size()
        self._grid = process_image(self.src, w, h, self.settings)
        pmax = max(self.settings.pmax, 1e-6)
        shade = (255 - np.clip(self._grid / pmax, 0, 1) * 235).astype(np.uint8)
        shade = np.ascontiguousarray(shade)
        hh, ww = shade.shape
        self._qimg = QtGui.QImage(shade.data, ww, hh, ww, QtGui.QImage.Format_Grayscale8).copy()
        self.dirty = False
        self.update()

    def processed_grid(self):
        if self.dirty or self._grid is None:
            self.refresh()
        return self._grid

    def paint(self, painter, option, widget=None):
        painter.save()
        if not self.settings.enabled:
            painter.setOpacity(0.35)
        # la vista tiene Y hacia arriba: se voltea para que la imagen no salga invertida
        painter.translate(0, self.rect.height())
        painter.scale(1, -1)
        painter.setRenderHint(QtGui.QPainter.SmoothPixmapTransform, False)
        painter.drawImage(QtCore.QRectF(0, 0, self.rect.width(), self.rect.height()), self._qimg)
        painter.restore()
        if self.isSelected():
            pen = QtGui.QPen(QtGui.QColor("#1e88e5"))
            pen.setCosmetic(True)
            pen.setStyle(Qt.DashLine)
            painter.setPen(pen)
            painter.drawRect(self.rect)

    def itemChange(self, change, value):
        if change in (QtWidgets.QGraphicsItem.ItemScaleHasChanged,
                      QtWidgets.QGraphicsItem.ItemTransformHasChanged):
            self.dirty = True
        if change in (QtWidgets.QGraphicsItem.ItemPositionHasChanged,
                      QtWidgets.QGraphicsItem.ItemScaleHasChanged,
                      QtWidgets.QGraphicsItem.ItemTransformHasChanged):
            if self.on_change:
                self.on_change()
        return super().itemChange(change, value)


class Canvas(QtWidgets.QGraphicsView):
    """Lienzo con Y hacia arriba y herramientas de dibujo."""
    sig_mouse = pyqtSignal(float, float)
    sig_files = pyqtSignal(list)
    sig_shape = pyqtSignal(str, list)          # tipo, [np.array]
    sig_text = pyqtSignal(float, float)        # punto donde insertar texto
    sig_tool_done = pyqtSignal()
    sig_cut_point = pyqtSignal(float, float, float)          # x, y, tolerancia (mm)
    sig_cut_line = pyqtSignal(float, float, float, float)    # cuchilla
    sig_resize_info = pyqtSignal(float, float)               # ancho, alto mientras se escala
    sig_context = pyqtSignal(float, float, QtCore.QPoint)    # x, y en el lienzo + posición global
    sig_bed_context = pyqtSignal(float, float, QtCore.QPoint)  # clic derecho en un área vacía
    sig_click = pyqtSignal(float, float)                     # clic izquierdo (para activar la cama)
    sig_zoom = pyqtSignal()                                  # cambió el zoom
    sig_rotate = pyqtSignal(float)                           # rotación con el ratón (grados, + antihorario)
    sig_rotate_info = pyqtSignal(float)                      # ángulo mientras se gira

    DRAG_TOOLS = ("line", "rect", "ellipse", "polygon")

    def __init__(self, scene):
        super().__init__(scene)
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setDragMode(QtWidgets.QGraphicsView.RubberBandDrag)
        self.setTransformationAnchor(QtWidgets.QGraphicsView.AnchorUnderMouse)
        self.setMouseTracking(True)
        self.setAcceptDrops(True)
        self.setBackgroundBrush(QtGui.QColor("#d9d9d9"))
        self.setTransform(QtGui.QTransform.fromScale(1.5, -1.5))  # Y hacia arriba
        self._pan = None
        self.tool = "select"
        self.color = "#000000"
        self.sides = 6
        self.snap = False
        self._start = None
        self._pts = []
        self._temp = None
        # tiradores de redimensionado (los conecta la ventana principal)
        self.get_sel = None        # () -> lista de objetos seleccionados (editables)
        self.get_locked = None     # () -> objetos seleccionados bloqueados
        self.get_rect = None       # (items) -> QRectF de la selección
        self.keep_ratio = None     # () -> bool (casilla "Mantener proporción")
        self._resize = None
        self._rotate = None
        self.ruler_origin = (0.0, 0.0)   # origen de las reglas = esquina de la cama activa
        self.setViewportUpdateMode(QtWidgets.QGraphicsView.FullViewportUpdate)
        # reglas
        S = Ruler.SIZE
        self.setViewportMargins(S, S, 0, 0)
        self.hruler = Ruler(self, True)
        self.vruler = Ruler(self, False)
        self.ruler_corner = QtWidgets.QLabel("mm", self)
        self.ruler_corner.setAlignment(Qt.AlignCenter)
        f = self.ruler_corner.font()
        f.setPointSizeF(max(6.5, f.pointSizeF() - 2))
        self.ruler_corner.setFont(f)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        g = self.viewport().geometry()
        S = Ruler.SIZE
        self.hruler.setGeometry(g.left(), g.top() - S, g.width(), S)
        self.vruler.setGeometry(g.left() - S, g.top(), S, g.height())
        self.ruler_corner.setGeometry(g.left() - S, g.top() - S, S, S)

    def update_rulers(self):
        self.hruler.update()
        self.vruler.update()

    # ── herramientas ──
    def set_tool(self, tool):
        self.cancel_drawing()
        self.tool = tool
        sel = tool == "select"
        self.setDragMode(QtWidgets.QGraphicsView.RubberBandDrag if sel
                         else QtWidgets.QGraphicsView.NoDrag)
        self.viewport().setCursor(Qt.ArrowCursor if sel else Qt.CrossCursor)
        if not sel:
            self.scene().clearSelection()

    def cancel_drawing(self):
        if self._temp is not None:
            self.scene().removeItem(self._temp)
            self._temp = None
        self._start = None
        self._pts = []

    def _scene_pt(self, e):
        p = self.mapToScene(e.pos())
        x, y = p.x(), p.y()
        if self.snap:
            x, y = round(x), round(y)
        return x, y

    def _constrain(self, x, y, mods):
        """Shift: cuadrado/círculo o línea a 45°."""
        if not (mods & Qt.ShiftModifier) or self._start is None:
            return x, y
        x0, y0 = self._start
        dx, dy = x - x0, y - y0
        if self.tool == "line":
            ang = round(math.atan2(dy, dx) / (math.pi / 4)) * (math.pi / 4)
            L = math.hypot(dx, dy)
            return x0 + L * math.cos(ang), y0 + L * math.sin(ang)
        m = max(abs(dx), abs(dy))
        return x0 + math.copysign(m, dx or 1), y0 + math.copysign(m, dy or 1)

    def _show_temp(self, polys):
        path = QtGui.QPainterPath()
        for p in polys:
            path.moveTo(p[0, 0], p[0, 1])
            for x, y in p[1:]:
                path.lineTo(x, y)
        if self._temp is None:
            pen = QtGui.QPen(QtGui.QColor(self.color if QtGui.QColor(self.color).lightness() > 60
                                          or not DesignItem.dark else "#e8e8e8"))
            pen.setCosmetic(True)
            pen.setWidthF(1.3)
            pen.setStyle(Qt.DashLine)
            self._temp = self.scene().addPath(path, pen)
            self._temp.setZValue(200)
        else:
            self._temp.setPath(path)

    def _finish_polyline(self):
        pts = _clean(np.array(self._pts, dtype=float)) if self._pts else []
        if len(pts) >= 2:
            self.sig_shape.emit("polyline", [pts])
        self.cancel_drawing()
        self.sig_tool_done.emit()

    # ── eventos ──
    def wheelEvent(self, e):
        f = 1.2 if e.angleDelta().y() > 0 else 1 / 1.2
        self.scale(f, f)
        self.sig_zoom.emit()

    def _px_to_mm(self, px):
        return px / max(abs(self.transform().m11()), 1e-6)

    # ── tiradores para escalar con el ratón ──
    HANDLE_PX = 9
    # nombre: (hx, hy)  hx: -1 izq / +1 der / 0;  hy: -1 abajo / +1 arriba / 0  (Y hacia arriba)
    HANDLES = {"tl": (-1, 1), "t": (0, 1), "tr": (1, 1), "r": (1, 0),
               "br": (1, -1), "b": (0, -1), "bl": (-1, -1), "l": (-1, 0)}
    CURSORS = {"tl": Qt.SizeFDiagCursor, "br": Qt.SizeFDiagCursor, "tr": Qt.SizeBDiagCursor,
               "bl": Qt.SizeBDiagCursor, "l": Qt.SizeHorCursor, "r": Qt.SizeHorCursor,
               "t": Qt.SizeVerCursor, "b": Qt.SizeVerCursor}

    def _sel_and_rect(self):
        if self.tool != "select" or self.get_sel is None:
            return [], None
        items = self.get_sel()
        if not items:
            return [], None
        return items, self.get_rect(items)

    def _handle_points(self, r):
        cx, cy = r.center().x(), r.center().y()
        xs = {-1: r.left(), 0: cx, 1: r.right()}
        ys = {-1: r.top(), 0: cy, 1: r.bottom()}       # top() = Y mínima (abajo en pantalla)
        pts = {}
        for name, (hx, hy) in self.HANDLES.items():
            if r.width() < 1e-6 and hx != 0:
                continue                                 # línea vertical: solo arriba/abajo
            if r.height() < 1e-6 and hy != 0:
                continue                                 # línea horizontal: solo izq./der.
            if r.width() < 1e-6 and r.height() < 1e-6:
                continue
            pts[name] = QtCore.QPointF(xs[hx], ys[hy])
        return pts

    def _handle_at(self, pos):
        items, r = self._sel_and_rect()
        if r is None:
            return None, items, r
        for name, p in self._handle_points(r).items():
            q = self.mapFromScene(p)
            if abs(q.x() - pos.x()) <= self.HANDLE_PX and abs(q.y() - pos.y()) <= self.HANDLE_PX:
                return name, items, r
        return None, items, r

    # ── tirador de rotación (círculo sobre el centro superior de la selección) ──
    ROT_PX = 26

    def _rot_handle_px(self, items, r):
        if r is None or not items or all(getattr(i, "locked", False) for i in items):
            return None
        q = self.mapFromScene(QtCore.QPointF(r.center().x(), r.bottom()))   # bottom() = Y máx. = arriba
        return QtCore.QPointF(q.x(), q.y() - self.ROT_PX), QtCore.QPointF(q)

    def _on_rot_handle(self, pos):
        items, r = self._sel_and_rect()
        h = self._rot_handle_px(items, r)
        if h is None:
            return None
        if math.hypot(h[0].x() - pos.x(), h[0].y() - pos.y()) <= 9:
            return items, r
        return None

    def _rot_cursor(self):
        if getattr(self, "_rot_cur", None) is None:
            self._rot_cur = QtGui.QCursor(make_tool_icon("rot_ccw", 24).pixmap(24, 24), 12, 12)
        return self._rot_cur

    def _rot_angle_at(self, e):
        R = self._rotate
        p = self.mapToScene(e.pos())
        c = R["center"]
        a = math.degrees(math.atan2(p.y() - c.y(), p.x() - c.x())) - R["a0"]
        a = (a + 180.0) % 360.0 - 180.0
        if e.modifiers() & Qt.ShiftModifier:
            a = round(a / 15.0) * 15.0          # Shift: de 15 en 15 grados
        return a

    def _ghost_polys(self, items):
        """Contornos de los objetos en coordenadas del lienzo (para la vista previa al girar)."""
        out, budget = [], 40000
        for it in items:
            if getattr(it, "locked", False):
                continue
            T = it.sceneTransform()
            M = np.array([[T.m11(), T.m12()], [T.m21(), T.m22()]])
            d = np.array([T.dx(), T.dy()])
            if isinstance(it, DesignItem):
                polys = [p for _, ps in it.shapes for p in ps]
            else:
                r = it.boundingRect()
                polys = [np.array([[r.left(), r.top()], [r.right(), r.top()], [r.right(), r.bottom()],
                                   [r.left(), r.bottom()], [r.left(), r.top()]])]
            n = sum(len(p) for p in polys) or 1
            step = max(1, int(n / budget))
            for p in polys:
                q = p[::step] if step > 1 and len(p) > 2 * step else p
                out.append(np.asarray(q, float) @ M + d)
        return out

    def contextMenuEvent(self, e):
        if self.tool != "select":
            return
        DesignItem.pick_width = self._px_to_mm(10)
        it = None
        for cand in self.items(e.pos()):
            if isinstance(cand, (DesignItem, ImageItem)) and cand.isVisible():
                it = cand
                break
        p = self.mapToScene(e.pos())
        if it is None:
            self.sig_bed_context.emit(p.x(), p.y(), e.globalPos())
            return
        if not it.isSelected():
            self.scene().clearSelection()
            it.setSelected(True)
        self.sig_context.emit(p.x(), p.y(), e.globalPos())

    @staticmethod
    def draw_lock(painter, x, y):
        """Candado pequeño en blanco y negro con esquina superior izquierda en (x, y) píxeles."""
        painter.save()
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.setPen(QtGui.QPen(QtGui.QColor("#000000"), 1.6))
        painter.setBrush(Qt.NoBrush)
        painter.drawArc(QtCore.QRectF(x + 3, y, 8, 9), 0, 180 * 16)
        painter.drawLine(QtCore.QPointF(x + 3, y + 4.5), QtCore.QPointF(x + 3, y + 6))
        painter.drawLine(QtCore.QPointF(x + 11, y + 4.5), QtCore.QPointF(x + 11, y + 6))
        painter.setBrush(QtGui.QColor("#ffffff"))
        painter.drawRoundedRect(QtCore.QRectF(x + 1, y + 6, 12, 9), 1.5, 1.5)
        painter.setBrush(QtGui.QColor("#000000"))
        painter.setPen(Qt.NoPen)
        painter.drawEllipse(QtCore.QPointF(x + 7, y + 10.5), 1.6, 1.6)
        painter.restore()

    def drawForeground(self, painter, rect):
        self.update_rulers()
        ghost = getattr(self, "pattern_ghost", None)
        if ghost:
            gp = QtGui.QPen(QtGui.QColor("#ff9800"))
            gp.setCosmetic(True)
            gp.setWidthF(1.2)
            gp.setStyle(Qt.DashLine)
            painter.save()
            painter.setPen(gp)
            painter.setBrush(Qt.NoBrush)
            for q in ghost:
                painter.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(x, y) for x, y in q]))
            painter.restore()
        if self.get_locked is not None and self.tool == "select":
            for it in self.get_locked():
                r = it.scene_rect()
                q = self.mapFromScene(QtCore.QPointF(r.right(), r.bottom()))   # esquina sup. derecha
                painter.save()
                painter.resetTransform()
                self.draw_lock(painter, q.x() + 3, q.y() - 17)
                painter.restore()
        items, r = self._sel_and_rect()
        if r is None:
            return
        k = self._px_to_mm(1)
        pen = QtGui.QPen(QtGui.QColor("#1e88e5"))
        pen.setCosmetic(True)
        if len(items) > 1:
            pen.setStyle(Qt.DashLine)
            painter.setPen(pen)
            painter.setBrush(Qt.NoBrush)
            painter.drawRect(r)
        pen.setStyle(Qt.SolidLine)
        painter.setPen(pen)
        painter.setBrush(QtGui.QColor("#ffffff"))
        h = self.HANDLE_PX * k
        if self._rotate is None:
            for p in self._handle_points(r).values():
                painter.drawRect(QtCore.QRectF(p.x() - h / 2, p.y() - h / 2, h, h))
        hp = self._rot_handle_px(items, r)
        if hp is not None and self._rotate is None:
            painter.save()
            painter.resetTransform()
            painter.setRenderHint(QtGui.QPainter.Antialiasing)
            painter.setPen(QtGui.QPen(QtGui.QColor("#1e88e5"), 1))
            painter.drawLine(hp[1], QtCore.QPointF(hp[0].x(), hp[0].y() + 6))
            painter.setBrush(QtGui.QColor("#ffffff"))
            painter.drawEllipse(hp[0], 6, 6)
            painter.setBrush(Qt.NoBrush)
            painter.drawArc(QtCore.QRectF(hp[0].x() - 3, hp[0].y() - 3, 6, 6), 30 * 16, 270 * 16)
            painter.restore()
        if self._rotate is not None:
            R = self._rotate
            a = math.radians(R["angle"])
            c = np.array([R["center"].x(), R["center"].y()])
            Rm = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])   # fila · Rm
            gp = QtGui.QPen(QtGui.QColor("#1e88e5"))
            gp.setCosmetic(True)
            gp.setStyle(Qt.DashLine)
            painter.setPen(gp)
            painter.setBrush(Qt.NoBrush)
            for p in R["ghost"]:
                q = (p - c) @ Rm + c
                painter.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(x, y) for x, y in q]))
            painter.save()
            painter.resetTransform()
            painter.setRenderHint(QtGui.QPainter.Antialiasing)
            cp = QtCore.QPointF(self.mapFromScene(R["center"]))
            painter.setPen(QtGui.QPen(QtGui.QColor("#1e88e5"), 1.5))
            painter.drawLine(QtCore.QPointF(cp.x() - 6, cp.y()), QtCore.QPointF(cp.x() + 6, cp.y()))
            painter.drawLine(QtCore.QPointF(cp.x(), cp.y() - 6), QtCore.QPointF(cp.x(), cp.y() + 6))
            mp = QtCore.QPointF(R.get("mouse", cp))
            painter.drawLine(cp, mp)
            txt = f"{R['angle']:+.1f}°"
            fm = painter.fontMetrics()
            box = QtCore.QRectF(mp.x() + 14, mp.y() + 10, fm.horizontalAdvance(txt) + 10, fm.height() + 4)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QtGui.QColor(30, 136, 229, 220))
            painter.drawRoundedRect(box, 3, 3)
            painter.setPen(QtGui.QColor("#ffffff"))
            painter.drawText(box, Qt.AlignCenter, txt)
            painter.restore()

    def _do_resize(self, e):
        R = self._resize
        p = self.mapToScene(e.pos())
        hx, hy = self.HANDLES[R["handle"]]
        r0 = R["rect"]
        ax = r0.right() if hx == -1 else r0.left()
        ay = r0.bottom() if hy == -1 else r0.top()
        kx = ky = 1.0
        if hx != 0 and r0.width() > 1e-6:
            kx = max((p.x() - ax) * hx, 0.2) / r0.width()
        if hy != 0 and r0.height() > 1e-6:
            ky = max((p.y() - ay) * hy, 0.2) / r0.height()
        prop = bool(self.keep_ratio and self.keep_ratio())
        if e.modifiers() & Qt.ShiftModifier:
            prop = not prop                     # Shift invierte "Mantener proporción"
        if prop:
            if hx != 0 and hy != 0:
                kx = ky = kx if abs(kx - 1) >= abs(ky - 1) else ky
            elif hx != 0:
                ky = kx
            else:
                kx = ky
        px = ax if hx != 0 else r0.center().x()
        py = ay if hy != 0 else r0.center().y()
        for it, T0, P0 in R["orig"]:
            it.setTransform(T0)
            it.setPos(P0)
            ri = it.scene_rect()
            it.setTransform(QtGui.QTransform.fromScale(T0.m11() * kx, T0.m22() * ky))
            r1 = it.scene_rect()
            it.moveBy(px + (ri.left() - px) * kx - r1.left(), py + (ri.top() - py) * ky - r1.top())
        nr = self.get_rect([o[0] for o in R["orig"]])
        self.sig_resize_info.emit(nr.width(), nr.height())
        self.viewport().update()

    def mousePressEvent(self, e):
        DesignItem.pick_width = self._px_to_mm(10)
        if self.tool == "cut" and e.button() == Qt.LeftButton:
            self._start = self._scene_pt(e)
            self._press_px = e.pos()
            return
        if e.button() == Qt.LeftButton:
            p = self.mapToScene(e.pos())
            self.sig_click.emit(p.x(), p.y())
        if self.tool == "select" and e.button() == Qt.LeftButton:
            hit = self._on_rot_handle(e.pos())
            if hit is not None:
                items, r = hit
                c = r.center()
                p = self.mapToScene(e.pos())
                self._rotate = dict(center=QtCore.QPointF(c), angle=0.0, mouse=e.pos(),
                                    a0=math.degrees(math.atan2(p.y() - c.y(), p.x() - c.x())),
                                    ghost=self._ghost_polys(items))
                self.viewport().setCursor(self._rot_cursor())
                self.viewport().update()
                return
            name, items, r = self._handle_at(e.pos())
            if name:
                self._resize = dict(handle=name, rect=QtCore.QRectF(r),
                                    orig=[(it, it.transform(), it.pos()) for it in items])
                return
        if e.button() == Qt.MiddleButton:
            self._pan = e.pos()
            self.viewport().setCursor(Qt.ClosedHandCursor)
            return
        if self.tool != "select":
            if e.button() == Qt.RightButton:
                if self.tool == "polyline":
                    self._finish_polyline()
                else:
                    self.cancel_drawing()
                return
            if e.button() != Qt.LeftButton:
                return
            x, y = self._scene_pt(e)
            if self.tool in self.DRAG_TOOLS:
                self._start = (x, y)
            elif self.tool == "polyline":
                if len(self._pts) >= 2 and math.hypot(x - self._pts[0][0], y - self._pts[0][1]) < \
                        6 / max(self.transform().m11(), 1e-6):
                    self._pts.append(tuple(self._pts[0]))   # clic en el primer punto: cerrar
                    self._finish_polyline()
                    return
                self._pts.append((x, y))
            elif self.tool == "text":
                self.sig_text.emit(x, y)
            return
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self._resize is not None:
            self._do_resize(e)
            return
        if self._rotate is not None:
            self._rotate["angle"] = self._rot_angle_at(e)
            self._rotate["mouse"] = e.pos()
            self.sig_rotate_info.emit(self._rotate["angle"])
            self.viewport().update()
            return
        if self.tool == "select" and not e.buttons():
            if self._on_rot_handle(e.pos()) is not None:
                self.viewport().setCursor(self._rot_cursor())
            else:
                name, _, _ = self._handle_at(e.pos())
                self.viewport().setCursor(self.CURSORS[name] if name else Qt.ArrowCursor)
        if self._pan is not None:
            d = e.pos() - self._pan
            self._pan = e.pos()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - d.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - d.y())
            return
        x, y = self._scene_pt(e)
        self.sig_mouse.emit(x, y)
        self.hruler.cursor_val = x - self.ruler_origin[0]
        self.vruler.cursor_val = y - self.ruler_origin[1]
        self.update_rulers()
        if self.tool in self.DRAG_TOOLS and self._start is not None:
            x, y = self._constrain(x, y, e.modifiers())
            self._show_temp(shape_polys(self.tool, *self._start, x, y, self.sides))
            return
        if self.tool == "polyline" and self._pts:
            self._show_temp([np.array(self._pts + [(x, y)], dtype=float)])
            return
        if self.tool == "cut" and self._start is not None:
            if (e.pos() - self._press_px).manhattanLength() > 5:
                self._show_temp([np.array([self._start, (x, y)], dtype=float)])
            return
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if self._rotate is not None and e.button() == Qt.LeftButton:
            a = self._rot_angle_at(e)
            self._rotate = None
            self.viewport().setCursor(Qt.ArrowCursor)
            self.viewport().update()
            if abs(a) > 0.05:
                self.sig_rotate.emit(a)
            return
        if self._resize is not None and e.button() == Qt.LeftButton:
            self._do_resize(e)
            self._resize = None
            self.viewport().update()
            return
        if e.button() == Qt.MiddleButton:
            self._pan = None
            self.viewport().setCursor(Qt.ArrowCursor if self.tool == "select" else Qt.CrossCursor)
            return
        if self.tool == "cut" and self._start is not None and e.button() == Qt.LeftButton:
            x, y = self._scene_pt(e)
            x0, y0 = self._start
            dragged = (e.pos() - self._press_px).manhattanLength() > 5
            self.cancel_drawing()
            if dragged:
                self.sig_cut_line.emit(x0, y0, x, y)
            else:
                self.sig_cut_point.emit(x0, y0, self._px_to_mm(8))
            return
        if self.tool in self.DRAG_TOOLS and self._start is not None and e.button() == Qt.LeftButton:
            x, y = self._constrain(*self._scene_pt(e), e.modifiers())
            x0, y0 = self._start
            big = math.hypot(x - x0, y - y0) > 0.5
            ok = big if self.tool == "line" else (abs(x - x0) > 0.2 and abs(y - y0) > 0.2)
            polys = shape_polys(self.tool, x0, y0, x, y, self.sides) if ok else None
            self.cancel_drawing()
            if polys:
                self.sig_shape.emit(self.tool, polys)
                self.sig_tool_done.emit()
            return
        if self.tool != "select":
            return
        super().mouseReleaseEvent(e)

    def mouseDoubleClickEvent(self, e):
        if self.tool == "polyline":
            self._finish_polyline()
            return
        super().mouseDoubleClickEvent(e)

    def keyPressEvent(self, e):
        if self.tool == "polyline" and e.key() in (Qt.Key_Return, Qt.Key_Enter):
            self._finish_polyline()
            return
        if e.key() == Qt.Key_Escape:
            self.cancel_drawing()
            if self.tool != "select":
                self.sig_tool_done.emit()
            return
        super().keyPressEvent(e)

    def dragEnterEvent(self, e):
        if e.mimeData().hasUrls():
            e.acceptProposedAction()

    def dragMoveEvent(self, e):
        e.acceptProposedAction()

    def dropEvent(self, e):
        self.sig_files.emit([u.toLocalFile() for u in e.mimeData().urls()])


class LayerTable(QtWidgets.QTableWidget):
    """Tabla de capas que se reordena arrastrando la celda del color."""
    sig_row_moved = pyqtSignal(int, int)

    def __init__(self, *a):
        super().__init__(*a)
        self._drag_row = None
        self._press = None
        self._dragging = False
        self._line = QtWidgets.QFrame(self.viewport())
        self._line.setFrameShape(QtWidgets.QFrame.HLine)
        self._line.setStyleSheet("background:#1e88e5;")
        self._line.setFixedHeight(3)
        self._line.hide()
        self.viewport().setMouseTracking(True)

    def _target(self, y):
        r = self.rowAt(y)
        if r < 0:
            return self.rowCount()
        rect = self.visualRect(self.model().index(r, 0))
        return r + (1 if y > rect.center().y() else 0)

    def mousePressEvent(self, e):
        idx = self.indexAt(e.pos())
        if e.button() == Qt.LeftButton and idx.isValid() and idx.column() == 0:
            self._drag_row, self._press, self._dragging = idx.row(), e.pos(), False
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self._drag_row is None:
            idx = self.indexAt(e.pos())
            self.viewport().setCursor(Qt.OpenHandCursor if idx.isValid() and idx.column() == 0
                                      else Qt.ArrowCursor)
            return super().mouseMoveEvent(e)
        if not self._dragging and (e.pos() - self._press).manhattanLength() > 6:
            self._dragging = True
            self.viewport().setCursor(Qt.ClosedHandCursor)
        if self._dragging:
            t = self._target(e.pos().y())
            if t < self.rowCount():
                y = self.visualRect(self.model().index(t, 0)).top()
            else:
                y = self.visualRect(self.model().index(self.rowCount() - 1, 0)).bottom()
            self._line.setGeometry(0, max(0, y - 1), self.viewport().width(), 3)
            self._line.show()
            self._line.raise_()

    def mouseReleaseEvent(self, e):
        if self._drag_row is not None and self._dragging:
            t = self._target(e.pos().y())
            src = self._drag_row
            dst = t - 1 if t > src else t
            self._line.hide()
            self._drag_row, self._dragging = None, False
            self.viewport().setCursor(Qt.ArrowCursor)
            if dst != src:
                self.sig_row_moved.emit(src, dst)
            return
        self._drag_row, self._dragging = None, False
        self._line.hide()
        super().mouseReleaseEvent(e)


def fmt_time(t):
    t = int(round(t))
    h, m, sec = t // 3600, (t % 3600) // 60, t % 60
    return f"{h} h {m:02d} min {sec:02d} s" if h else f"{m} min {sec:02d} s"


def fmt_len(mm):
    return f"{mm / 1000:.2f} m" if mm >= 1000 else f"{mm:.0f} mm"


class PreviewDialog(QtWidgets.QDialog):
    """Ventana de vista previa: recorrido del láser, visibilidad y estadísticas."""

    def __init__(self, main, job):
        super().__init__(main)
        self.main = main
        self.job = job
        self.setWindowTitle("Vista previa del trabajo")
        self.setWindowFlags(Qt.Window | Qt.WindowMinMaxButtonsHint | Qt.WindowCloseButtonHint)
        self.resize(1150, 760)
        th = main.theme()

        # ── recorrido en orden ──
        self.steps = []     # (tipo, datos, color)  tipo: "vec" | "img"
        pos = np.array([0.0, 0.0])
        self.cut_len = self.travel_len = 0.0
        self.per_layer = []
        rapid = main.cfg.rapid
        for op in job:
            if op.kind == "vector":
                lay = op.layer
                lc = 0.0
                for _ in range(lay.passes):
                    for p in op.polys:
                        tr = np.array([pos, p[0]])
                        tl = float(np.hypot(*(p[0] - pos)))
                        cl = float(np.hypot(*np.diff(p, axis=0).T).sum())
                        self.travel_len += tl
                        self.cut_len += cl
                        lc += cl
                        self.steps.append(("vec", (tr, p), lay.color))
                        pos = p[-1]
                t = lc / max(lay.speed, 1) * 60
                self.per_layer.append((lay.color, f"{lay.speed:g} mm/min · {lay.power:g}%", lc, t))
            else:
                s = op.s
                rows = list(_raster_rows(op))
                span = sum((b - a) * op.dx for _, a, b in rows) * s.passes
                self.cut_len += span
                first = np.array([op.x0, op.y0 + op.h])
                self.travel_len += float(np.hypot(*(first - pos)))
                self.steps.append(("img", op, None))
                pos = np.array([op.x0 + op.w, op.y0])
                t = estimate_time([op], rapid)
                self.per_layer.append((None, f"Imagen {op.w:.0f}×{op.h:.0f} mm", span, t))
        self.time = estimate_time(job, rapid)
        mn, mx = job_bounds(job)

        # ── vista ──
        self.scene = QtWidgets.QGraphicsScene(self)
        self.view = QtWidgets.QGraphicsView(self.scene)
        self.view.setRenderHint(QtGui.QPainter.Antialiasing)
        self.view.setDragMode(QtWidgets.QGraphicsView.ScrollHandDrag)
        self.view.setTransformationAnchor(QtWidgets.QGraphicsView.AnchorUnderMouse)
        self.view.setBackgroundBrush(QtGui.QColor(th["canvas"]))
        self.view.setTransform(QtGui.QTransform.fromScale(1, -1))
        self.view.wheelEvent = self._wheel
        W, H = main.cfg.bed_w, main.cfg.bed_h
        bed = self.scene.addRect(0, 0, W, H, QtGui.QPen(Qt.NoPen), QtGui.QBrush(QtGui.QColor(th["bed"])))
        bed.setZValue(-10)
        pen = QtGui.QPen(QtGui.QColor(th["border"]))
        pen.setCosmetic(True)
        self.scene.addRect(0, 0, W, H, pen).setZValue(-9)
        self.scene.setSceneRect(-30, -30, W + 60, H + 60)

        self.img_items = []
        for kind, data, _ in self.steps:
            if kind == "img":
                op = data
                g = op.grid
                shade = np.ascontiguousarray((255 - np.clip(g / max(op.s.pmax, 1e-6), 0, 1) * 235)
                                             .astype(np.uint8))
                hh, ww = shade.shape
                qi = QtGui.QImage(shade.data, ww, hh, ww, QtGui.QImage.Format_Grayscale8).copy()
                pi = self.scene.addPixmap(QtGui.QPixmap.fromImage(qi))
                pi.setTransform(QtGui.QTransform(op.w / ww, 0, 0, -op.h / hh, op.x0, op.y0 + op.h))
                pi.setZValue(-5)
                self.img_items.append((len(self.img_items), pi))
        self.cut_items = {}
        self.travel_item = self.scene.addPath(QtGui.QPainterPath())
        tp = QtGui.QPen(QtGui.QColor("#e53935"))
        tp.setCosmetic(True)
        tp.setStyle(Qt.DashLine)
        self.travel_item.setPen(tp)
        self.travel_item.setZValue(5)
        hp = QtGui.QPen(QtGui.QColor("#1e88e5"))
        hp.setCosmetic(True)
        hp.setWidth(2)
        path = QtGui.QPainterPath()
        path.addEllipse(QtCore.QPointF(0, 0), 2.5, 2.5)
        path.moveTo(-5, 0); path.lineTo(5, 0); path.moveTo(0, -5); path.lineTo(0, 5)
        self.head = self.scene.addPath(path, hp)
        self.head.setZValue(10)

        # ── panel derecho ──
        side = QtWidgets.QWidget()
        sv = QtWidgets.QVBoxLayout(side)
        g = QtWidgets.QGroupBox("Mostrar")
        gv = QtWidgets.QVBoxLayout(g)
        self.chk_cut = QtWidgets.QCheckBox("Trazos de corte / grabado")
        self.chk_travel = QtWidgets.QCheckBox("Ruta del láser (desplazamientos con láser apagado)")
        self.chk_img = QtWidgets.QCheckBox("Imágenes")
        for c in (self.chk_cut, self.chk_travel, self.chk_img):
            c.setChecked(True)
            c.toggled.connect(self.redraw)
            gv.addWidget(c)
        self.chk_img.setVisible(bool(self.img_items))
        sv.addWidget(g)

        g = QtWidgets.QGroupBox("Estadísticas")
        f = QtWidgets.QFormLayout(g)
        big = QtGui.QFont()
        big.setPointSize(big.pointSize() + 3)
        big.setBold(True)
        self.lbl_time = QtWidgets.QLabel(fmt_time(self.time))
        self.lbl_time.setFont(big)
        self.lbl_cut = QtWidgets.QLabel(fmt_len(self.cut_len))
        self.lbl_cut.setFont(big)
        f.addRow("Tiempo estimado:", self.lbl_time)
        f.addRow("Longitud de corte:", self.lbl_cut)
        f.addRow("Desplazamientos:", QtWidgets.QLabel(fmt_len(self.travel_len)))
        nv = sum(1 for k, _, _ in self.steps if k == "vec")
        f.addRow("Trazos (con pasadas):", QtWidgets.QLabel(str(nv)))
        f.addRow("Tamaño del trabajo:", QtWidgets.QLabel(f"{mx[0] - mn[0]:.1f} × {mx[1] - mn[1]:.1f} mm"))
        note = QtWidgets.QLabel("El tiempo es aproximado: no incluye aceleraciones.")
        note.setEnabled(False)
        note.setWordWrap(True)
        f.addRow(note)
        out = main.outside_note(job)
        if out:
            w_out = QtWidgets.QLabel(out + "\n(se cambia en Láser → «Fuera de la cama»)")
            w_out.setWordWrap(True)
            w_out.setStyleSheet("color:#f57c00; font-weight:bold;")
            f.addRow(w_out)
        sv.addWidget(g)

        g = QtWidgets.QGroupBox("Por capa (en orden de ejecución)")
        gl = QtWidgets.QVBoxLayout(g)
        tb = QtWidgets.QTableWidget(len(self.per_layer), 3)
        tb.setHorizontalHeaderLabels(["Capa", "Corte", "Tiempo"])
        tb.verticalHeader().setVisible(False)
        tb.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        tb.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        for r, (color, desc, ln, t) in enumerate(self.per_layer):
            it = QtWidgets.QTableWidgetItem(desc)
            if color:
                it.setBackground(QtGui.QColor(color))
                it.setForeground(QtGui.QColor("white" if QtGui.QColor(color).lightness() < 128 else "black"))
            tb.setItem(r, 0, it)
            tb.setItem(r, 1, QtWidgets.QTableWidgetItem(fmt_len(ln)))
            tb.setItem(r, 2, QtWidgets.QTableWidgetItem(fmt_time(t)))
        gl.addWidget(tb)
        sv.addWidget(g, 1)

        g = QtWidgets.QGroupBox("Recorrido paso a paso")
        gv = QtWidgets.QVBoxLayout(g)
        self.slider = QtWidgets.QSlider(Qt.Horizontal)
        self.slider.setRange(0, len(self.steps))
        self.slider.setValue(len(self.steps))
        self.slider.valueChanged.connect(self.redraw)
        h = QtWidgets.QHBoxLayout()
        self.btn_play = QtWidgets.QPushButton("▶ Reproducir")
        self.btn_play.setCheckable(True)
        self.btn_play.toggled.connect(self._play)
        self.lbl_step = QtWidgets.QLabel()
        h.addWidget(self.btn_play)
        h.addWidget(self.lbl_step, 1)
        gv.addWidget(self.slider)
        gv.addLayout(h)
        sv.addWidget(g)
        self.timer = QtCore.QTimer(self, interval=30)
        self.timer.timeout.connect(self._tick)

        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
        bb.button(QtWidgets.QDialogButtonBox.Close).setText("Cerrar")
        bb.rejected.connect(self.reject)
        sv.addWidget(bb)

        split = QtWidgets.QSplitter()
        split.addWidget(self.view)
        side.setMinimumWidth(340)
        split.addWidget(side)
        split.setStretchFactor(0, 1)
        lay = QtWidgets.QHBoxLayout(self)
        lay.addWidget(split)
        self.redraw()
        QtCore.QTimer.singleShot(0, self.fit)

    def _wheel(self, e):
        f = 1.2 if e.angleDelta().y() > 0 else 1 / 1.2
        self.view.scale(f, f)

    def fit(self):
        mn, mx = job_bounds(self.job)
        r = QtCore.QRectF(QtCore.QPointF(mn[0], mn[1]), QtCore.QPointF(mx[0], mx[1]))
        m = max(r.width(), r.height()) * 0.08 + 5
        self.view.fitInView(r.adjusted(-m, -m, m, m), Qt.KeepAspectRatio)

    def _play(self, on):
        if on:
            if self.slider.value() >= self.slider.maximum():
                self.slider.setValue(0)
            self.btn_play.setText("❚❚ Pausa")
            self.timer.start()
        else:
            self.btn_play.setText("▶ Reproducir")
            self.timer.stop()

    def _tick(self):
        n = self.slider.maximum()
        step = max(1, n // 300)
        v = self.slider.value() + step
        if v >= n:
            self.slider.setValue(n)
            self.btn_play.setChecked(False)
        else:
            self.slider.setValue(v)

    def redraw(self, *a):
        k = self.slider.value()
        travel = QtGui.QPainterPath()
        cuts = {}
        last = QtCore.QPointF(0, 0)
        img_i = 0
        for i, (kind, data, color) in enumerate(self.steps[:k]):
            if kind == "vec":
                tr, p = data
                travel.moveTo(tr[0, 0], tr[0, 1])
                travel.lineTo(tr[1, 0], tr[1, 1])
                pp = cuts.setdefault(color, QtGui.QPainterPath())
                pp.moveTo(p[0, 0], p[0, 1])
                for x, y in p[1:]:
                    pp.lineTo(x, y)
                last = QtCore.QPointF(p[-1, 0], p[-1, 1])
            else:
                img_i += 1
                last = QtCore.QPointF(data.x0 + data.w, data.y0)
        self.travel_item.setPath(travel)
        self.travel_item.setVisible(self.chk_travel.isChecked())
        for c, it in list(self.cut_items.items()):
            if c not in cuts:
                it.setPath(QtGui.QPainterPath())
        for c, pp in cuts.items():
            if c not in self.cut_items:
                qc = QtGui.QColor(c)
                if DesignItem.dark and qc.lightness() < 70:
                    qc = QtGui.QColor("#e8e8e8")
                pen = QtGui.QPen(qc)
                pen.setCosmetic(True)
                pen.setWidthF(1.6)
                self.cut_items[c] = self.scene.addPath(QtGui.QPainterPath(), pen)
            self.cut_items[c].setPath(pp)
        for it in self.cut_items.values():
            it.setVisible(self.chk_cut.isChecked())
        for idx, pi in self.img_items:
            pi.setVisible(self.chk_img.isChecked() and idx < img_i)
        self.head.setPos(last)
        self.head.setVisible(0 < k < len(self.steps))
        self.lbl_step.setText(f"Paso {k} de {len(self.steps)}")

    def closeEvent(self, e):
        self.timer.stop()
        super().closeEvent(e)


def make_tool_icon(kind, size=24):
    """Íconos sencillos dibujados con QPainter (no dependen de archivos)."""
    pm = QtGui.QPixmap(size, size)
    pm.fill(Qt.transparent)
    p = QtGui.QPainter(pm)
    p.setRenderHint(QtGui.QPainter.Antialiasing)
    ink = QtGui.QColor("#7a7a7a")
    acc = QtGui.QColor("#1e88e5")
    pen = QtGui.QPen(ink, 2)
    p.setPen(pen)
    s = size
    if kind.startswith("align_"):
        m = kind[6:]
        p.setBrush(acc)
        p.setPen(Qt.NoPen)
        if m in ("left", "hcenter", "right"):
            bars = [(14, 5), (9, 13)]          # (largo, y)
            for L, y in bars:
                x = {"left": 4, "hcenter": (s - L) / 2, "right": s - 4 - L}[m]
                p.drawRect(QtCore.QRectF(x, y, L, 5))
            p.setPen(QtGui.QPen(ink, 2))
            x = {"left": 3, "hcenter": s / 2, "right": s - 3}[m]
            p.drawLine(QtCore.QPointF(x, 2), QtCore.QPointF(x, s - 2))
        else:
            bars = [(14, 5), (9, 13)]          # (largo, x)
            for L, x in bars:
                y = {"top": 4, "vcenter": (s - L) / 2, "bottom": s - 4 - L}[m]
                p.drawRect(QtCore.QRectF(x, y, 5, L))
            p.setPen(QtGui.QPen(ink, 2))
            y = {"top": 3, "vcenter": s / 2, "bottom": s - 3}[m]
            p.drawLine(QtCore.QPointF(2, y), QtCore.QPointF(s - 2, y))
    elif kind in ("dist_h", "dist_v"):
        p.setBrush(acc)
        p.setPen(Qt.NoPen)
        for i in range(3):
            if kind == "dist_h":
                p.drawRect(QtCore.QRectF(3 + i * 7, 6, 4, 12))
            else:
                p.drawRect(QtCore.QRectF(6, 3 + i * 7, 12, 4))
    elif kind in ("rot_ccw", "rot_cw", "rot_180"):
        ink = acc                                   # mismo azul que el resto de íconos
        p.setPen(QtGui.QPen(ink, 2.2, Qt.SolidLine, Qt.RoundCap))
        p.setBrush(Qt.NoBrush)
        rect = QtCore.QRectF(5, 5, s - 10, s - 10)
        ccw = kind != "rot_cw"
        start, span = (90, 270) if kind == "rot_ccw" else ((90, -270) if kind == "rot_cw" else (0, 180))
        p.drawArc(rect, int(start * 16), int(span * 16))
        # punta de flecha al final del arco, en la dirección del giro
        e = math.radians(start + span)
        cx, cy, rr = s / 2, s / 2, (s - 10) / 2
        P = np.array([cx + rr * math.cos(e), cy - rr * math.sin(e)])
        t = np.array([-math.sin(e), -math.cos(e)]) if ccw else np.array([math.sin(e), math.cos(e)])
        n = np.array([-t[1], t[0]])
        pts = [P + t * 4.5, P - t * 2 + n * 4, P - t * 2 - n * 4]
        p.setPen(Qt.NoPen)
        p.setBrush(ink)
        p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(*q) for q in pts]))
        if kind == "rot_180":
            f = p.font()
            f.setPixelSize(9)
            f.setBold(True)
            p.setFont(f)
            p.setPen(ink)
            p.drawText(QtCore.QRectF(0, 9, s, s - 9), Qt.AlignCenter, "180")
    elif kind in ("undo", "redo"):
        d = 1 if kind == "redo" else -1
        p.setBrush(Qt.NoBrush)
        p.setPen(QtGui.QPen(acc, 2.4, Qt.SolidLine, Qt.RoundCap))
        path = QtGui.QPainterPath()
        if d < 0:
            path.moveTo(19, 19)
            path.cubicTo(19, 9, 13, 8, 6, 9)
            tip, back = QtCore.QPointF(4, 9), 1
        else:
            path.moveTo(5, 19)
            path.cubicTo(5, 9, 11, 8, 18, 9)
            tip, back = QtCore.QPointF(20, 9), -1
        p.drawPath(path)
        p.setPen(Qt.NoPen)
        p.setBrush(acc)
        p.drawPolygon(QtGui.QPolygonF([tip, tip + QtCore.QPointF(6 * back, -5),
                                       tip + QtCore.QPointF(6 * back, 5)]))
    elif kind == "save":
        p.setPen(QtGui.QPen(acc, 1.6))
        p.setBrush(Qt.NoBrush)
        p.drawRoundedRect(QtCore.QRectF(3.5, 3.5, 17, 17), 2, 2)
        p.setBrush(acc)
        p.setPen(Qt.NoPen)
        p.drawRect(QtCore.QRectF(7, 3.5, 10, 6))
        p.setBrush(QtGui.QColor("#ffffff"))
        p.drawRect(QtCore.QRectF(13.5, 4.5, 2.2, 4))
        p.setBrush(acc)
        p.drawRect(QtCore.QRectF(6.5, 13, 11, 7.5))
    elif kind in ("pattern_grid", "pattern_circ"):
        p.setPen(Qt.NoPen)
        if kind == "pattern_grid":
            for i in range(3):
                for j in range(3):
                    p.setBrush(acc if (i, j) == (0, 2) else QtGui.QColor(30, 136, 229, 110))
                    p.drawRoundedRect(QtCore.QRectF(3 + i * 6.5, 3 + j * 6.5, 5, 5), 1, 1)
        else:
            for k in range(8):
                a = math.radians(90 + k * 45)
                p.setBrush(acc if k == 0 else QtGui.QColor(30, 136, 229, 110))
                p.drawEllipse(QtCore.QPointF(12 + 8 * math.cos(a), 12 - 8 * math.sin(a)), 2.6, 2.6)
    elif kind in ("flip_h", "flip_v"):
        p.setBrush(acc)
        p.setPen(Qt.NoPen)
        if kind == "flip_h":
            p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(10, 5), QtCore.QPointF(10, 19), QtCore.QPointF(3, 19)]))
            p.setBrush(Qt.NoBrush)
            p.setPen(QtGui.QPen(acc, 1.5))
            p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(14, 5), QtCore.QPointF(14, 19), QtCore.QPointF(21, 19)]))
            p.setPen(QtGui.QPen(ink, 1.5, Qt.DashLine))
            p.drawLine(QtCore.QPointF(12, 2), QtCore.QPointF(12, 22))
        else:
            p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(5, 10), QtCore.QPointF(19, 10), QtCore.QPointF(19, 3)]))
            p.setBrush(Qt.NoBrush)
            p.setPen(QtGui.QPen(acc, 1.5))
            p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(5, 14), QtCore.QPointF(19, 14), QtCore.QPointF(19, 21)]))
            p.setPen(QtGui.QPen(ink, 1.5, Qt.DashLine))
            p.drawLine(QtCore.QPointF(2, 12), QtCore.QPointF(22, 12))
    p.end()
    return QtGui.QIcon(pm)


class Ruler(QtWidgets.QWidget):
    """Regla en milímetros pegada al borde del lienzo (origen abajo a la izquierda)."""
    SIZE = 22

    def __init__(self, view, horizontal):
        super().__init__(view)
        self.view, self.horizontal = view, horizontal
        self.cursor_val = None
        f = self.font()
        f.setPointSizeF(max(6.5, f.pointSizeF() - 2))
        self.setFont(f)

    @staticmethod
    def _steps(px_per_mm):
        for major in (0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000):
            if major * px_per_mm >= 55:
                break
        for div in (10, 5, 2, 1):
            if major / div * px_per_mm >= 5:
                return major, major / div
        return major, major

    def paintEvent(self, e):
        p = QtGui.QPainter(self)
        pal = self.palette()
        p.fillRect(self.rect(), pal.color(QtGui.QPalette.Window).darker(105))
        fg = pal.color(QtGui.QPalette.WindowText)
        p.setPen(fg)
        vp = self.view.viewport()
        ox, oy = getattr(self.view, "ruler_origin", (0.0, 0.0))
        if self.horizontal:
            n = vp.width()
            a = self.view.mapToScene(QtCore.QPoint(0, 0)).x() - ox
            b = self.view.mapToScene(QtCore.QPoint(n, 0)).x() - ox
        else:
            n = vp.height()
            a = self.view.mapToScene(QtCore.QPoint(0, 0)).y() - oy   # arriba (Y mayor)
            b = self.view.mapToScene(QtCore.QPoint(0, n)).y() - oy
        if n <= 0 or abs(b - a) < 1e-9:
            return
        ppm = n / abs(b - a)
        major, minor = self._steps(ppm)
        lo, hi = min(a, b), max(a, b)
        v = math.floor(lo / minor) * minor
        S = self.SIZE
        while v <= hi + minor:
            pix = (v - a) / (b - a) * n
            is_major = abs(v / major - round(v / major)) < 1e-6
            is_half = abs((v * 2) / major - round((v * 2) / major)) < 1e-6
            L = 10 if is_major else (6 if is_half else 3)
            if self.horizontal:
                p.drawLine(QtCore.QPointF(pix, S - L), QtCore.QPointF(pix, S))
                if is_major:
                    p.drawText(QtCore.QPointF(pix + 2, 9), f"{v:g}")
            else:
                p.drawLine(QtCore.QPointF(S - L, pix), QtCore.QPointF(S, pix))
                if is_major:
                    p.save()
                    p.translate(9, pix - 2)
                    p.rotate(-90)
                    p.drawText(QtCore.QPointF(0, 0), f"{v:g}")
                    p.restore()
            v += minor
        if self.cursor_val is not None:
            pix = (self.cursor_val - a) / (b - a) * n
            p.setPen(QtGui.QPen(QtGui.QColor("#e53935"), 1))
            if self.horizontal:
                p.drawLine(QtCore.QPointF(pix, 0), QtCore.QPointF(pix, S))
            else:
                p.drawLine(QtCore.QPointF(0, pix), QtCore.QPointF(S, pix))
        p.setPen(pal.color(QtGui.QPalette.Mid))
        if self.horizontal:
            p.drawLine(0, S - 1, self.width(), S - 1)
        else:
            p.drawLine(S - 1, 0, S - 1, self.height())


class PatternDialog(QtWidgets.QDialog):
    """Patrón: repite la selección en una cuadrícula (filas × columnas) o en círculo.
    Muestra una vista previa naranja en el lienzo mientras se ajustan los valores."""

    def __init__(self, win, sel_rect, bed_rect, settings):
        super().__init__(win)
        self.win, self.r, self.bed = win, sel_rect, bed_rect
        self.setWindowTitle("Patrón")
        st = settings
        lay = QtWidgets.QVBoxLayout(self)
        self.tabs = QtWidgets.QTabWidget()
        lay.addWidget(self.tabs)

        def dsb(v, lo, hi, suf=" mm", dec=2):
            b = QtWidgets.QDoubleSpinBox(minimum=lo, maximum=hi, decimals=dec, suffix=suf)
            b.setValue(v)
            b.setKeyboardTracking(False)
            return b

        def isb(v, lo, hi):
            b = QtWidgets.QSpinBox(minimum=lo, maximum=hi)
            b.setValue(v)
            b.setKeyboardTracking(False)
            return b

        # ── rectangular ──
        w = QtWidgets.QWidget()
        f = QtWidgets.QFormLayout(w)
        self.cols = isb(int(st.get("cols", 3)), 1, 500)
        self.rows = isb(int(st.get("rows", 2)), 1, 500)
        self.gx = dsb(float(st.get("gx", 5)), -2000, 2000)
        self.gy = dsb(float(st.get("gy", 5)), -2000, 2000)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(["Espacio entre objetos", "Distancia entre centros"])
        self.mode.setCurrentIndex(int(st.get("mode", 0)))
        self.dirx = QtWidgets.QComboBox()
        self.dirx.addItems(["Hacia la derecha →", "Hacia la izquierda ←"])
        self.dirx.setCurrentIndex(int(st.get("dirx", 0)))
        self.diry = QtWidgets.QComboBox()
        self.diry.addItems(["Hacia abajo ↓", "Hacia arriba ↑"])
        self.diry.setCurrentIndex(int(st.get("diry", 0)))
        f.addRow("Columnas:", self.cols)
        f.addRow("Filas:", self.rows)
        f.addRow("Medir:", self.mode)
        f.addRow("Separación horizontal:", self.gx)
        f.addRow("Separación vertical:", self.gy)
        f.addRow("Columnas:", self.dirx)
        f.addRow("Filas:", self.diry)
        f.labelForField(self.dirx).setText("Dirección columnas:")
        f.labelForField(self.diry).setText("Dirección filas:")
        self.tabs.addTab(w, make_tool_icon("pattern_grid"), "Rectangular")

        # ── circular ──
        w = QtWidgets.QWidget()
        f = QtWidgets.QFormLayout(w)
        self.n = isb(int(st.get("n", 6)), 2, 720)
        self.total = dsb(float(st.get("total", 360)), 1, 360, " °", 1)
        self.radius = dsb(float(st.get("radius", max(sel_rect.width(), sel_rect.height()) * 1.2)), 0.1, 5000)
        self.cw = QtWidgets.QComboBox()
        self.cw.addItems(["Antihorario ↺", "Horario ↻"])
        self.cw.setCurrentIndex(int(st.get("cw", 0)))
        self.rot = QtWidgets.QCheckBox("Girar cada copia hacia el centro")
        self.rot.setChecked(bool(st.get("rot", True)))
        f.addRow("Copias (en total):", self.n)
        f.addRow("Ángulo total:", self.total)
        f.addRow("Radio:", self.radius)
        f.addRow("Sentido:", self.cw)
        f.addRow("", self.rot)
        hint = QtWidgets.QLabel("El centro del círculo queda debajo de la selección, a la distancia del radio.\n"
                                "Con 360° las copias se reparten por todo el círculo.")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: gray;")
        f.addRow(hint)
        self.tabs.addTab(w, make_tool_icon("pattern_circ"), "Circular")
        self.tabs.setCurrentIndex(int(st.get("tab", 0)))

        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        lay.addWidget(self.info)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        bb.button(QtWidgets.QDialogButtonBox.Ok).setText("Crear copias")
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)
        for wdg in (self.cols, self.rows, self.gx, self.gy, self.n, self.total, self.radius):
            wdg.valueChanged.connect(self.update_preview)
        for wdg in (self.mode, self.dirx, self.diry, self.cw):
            wdg.currentIndexChanged.connect(self.update_preview)
        self.rot.toggled.connect(self.update_preview)
        self.tabs.currentChanged.connect(self.update_preview)
        self.mode.currentIndexChanged.connect(self._mode_changed)
        self._mode_changed(remember=False)
        self.update_preview()

    def _mode_changed(self, *_a, remember=True):
        # al pasar a «entre centros» propone el paso que deja la separación actual
        if not remember:
            return
        w, h = self.r.width(), self.r.height()
        for b, size in ((self.gx, w), (self.gy, h)):
            b.blockSignals(True)
            b.setValue(b.value() + size if self.mode.currentIndex() == 1 else b.value() - size)
            b.blockSignals(False)
        self.update_preview()

    def settings(self):
        return dict(tab=self.tabs.currentIndex(), cols=self.cols.value(), rows=self.rows.value(),
                    gx=self.gx.value(), gy=self.gy.value(), mode=self.mode.currentIndex(),
                    dirx=self.dirx.currentIndex(), diry=self.diry.currentIndex(), n=self.n.value(),
                    total=self.total.value(), radius=self.radius.value(), cw=self.cw.currentIndex(),
                    rot=self.rot.isChecked())

    def placements(self):
        """Lista de (dx, dy, ángulo°) para cada copia NUEVA (sin contar el original)."""
        out = []
        if self.tabs.currentIndex() == 0:
            w, h = self.r.width(), self.r.height()
            px = self.gx.value() + (w if self.mode.currentIndex() == 0 else 0)
            py = self.gy.value() + (h if self.mode.currentIndex() == 0 else 0)
            sx = 1 if self.dirx.currentIndex() == 0 else -1
            sy = -1 if self.diry.currentIndex() == 0 else 1          # Y hacia arriba en la cama
            for j in range(self.rows.value()):
                for i in range(self.cols.value()):
                    if i or j:
                        out.append((sx * i * px, sy * j * py, 0.0))
        else:
            n, tot, R = self.n.value(), self.total.value(), self.radius.value()
            step = tot / n if tot >= 359.999 else tot / max(n - 1, 1)
            if self.cw.currentIndex() == 1:
                step = -step
            for k in range(1, n):
                a = math.radians(k * step)
                # el original está arriba del centro (en (0, R) respecto al centro)
                dx, dy = -R * math.sin(a), R * math.cos(a) - R
                out.append((dx, dy, k * step if self.rot.isChecked() else 0.0))
        return out

    def update_preview(self, *_a):
        pl = self.placements()
        base = self.win.canvas._ghost_polys(self.win.selected_items())
        npts = sum(len(p) for p in base) * max(len(pl), 1)
        c = np.array([self.r.center().x(), self.r.center().y()])
        if npts > 150000:                                     # demasiados puntos: solo contornos
            rr = self.r
            base = [np.array([[rr.left(), rr.top()], [rr.right(), rr.top()], [rr.right(), rr.bottom()],
                              [rr.left(), rr.bottom()], [rr.left(), rr.top()]])]
        ghost, allpts = [], [np.array([[self.r.left(), self.r.top()], [self.r.right(), self.r.bottom()]])]
        for dx, dy, ang in pl:
            t = math.radians(ang)
            M = np.array([[math.cos(t), math.sin(t)], [-math.sin(t), math.cos(t)]])
            for p in base:
                q = (p - c) @ M + c + (dx, dy)
                ghost.append(q)
            allpts.append(np.array([[self.r.left() + dx, self.r.top() + dy],
                                    [self.r.right() + dx, self.r.bottom() + dy]]))
        self.win.canvas.pattern_ghost = ghost
        self.win.canvas.viewport().update()
        a = np.vstack(allpts + [np.asarray(g) for g in ghost])
        W, H = a[:, 0].max() - a[:, 0].min(), a[:, 1].max() - a[:, 1].min()
        out = (a[:, 0].min() < self.bed.left() - 0.01 or a[:, 0].max() > self.bed.right() + 0.01 or
               a[:, 1].min() < self.bed.top() - 0.01 or a[:, 1].max() > self.bed.bottom() + 0.01)
        txt = f"Se crearán <b>{len(pl)}</b> copia(s) · ocupa {W:.1f} × {H:.1f} mm"
        if out:
            txt += "<br><span style='color:#e53935'>⚠ Parte del patrón queda fuera de la cama.</span>"
        self.info.setText(txt)

    def done(self, r):
        self.win.canvas.pattern_ghost = None
        self.win.canvas.viewport().update()
        super().done(r)


class TextDialog(QtWidgets.QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Insertar texto")
        f = QtWidgets.QFormLayout(self)
        self.txt = QtWidgets.QPlainTextEdit()
        self.txt.setPlaceholderText("Escribe el texto (Enter = nueva línea)")
        self.txt.setFixedHeight(80)
        self.font = QtWidgets.QFontComboBox()
        self.height = QtWidgets.QDoubleSpinBox(minimum=1, maximum=500, value=10, decimals=1,
                                               suffix=" mm")
        self.height.setToolTip("Altura de las letras mayúsculas")
        self.bold = QtWidgets.QCheckBox("Negrita")
        self.italic = QtWidgets.QCheckBox("Cursiva")
        h = QtWidgets.QHBoxLayout()
        h.addWidget(self.bold); h.addWidget(self.italic)
        f.addRow("Texto:", self.txt)
        f.addRow("Fuente:", self.font)
        f.addRow("Altura:", self.height)
        f.addRow(h)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok |
                                        QtWidgets.QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        f.addRow(bb)


# ════════════════════════════════════════════════════════════════════════
#  CALIBRACIÓN
# ════════════════════════════════════════════════════════════════════════
def material_test_job(p_from, p_to, p_n, v_from, v_to, v_n, cell, gap, fill, interval,
                      labels, lbl_power, lbl_speed, unit_label, unit_div):
    """Cuadrícula de prueba: filas = potencia (abajo→arriba), columnas = velocidad.
    Velocidades en mm/min. Devuelve una lista de operaciones (job)."""
    powers = np.linspace(p_from, p_to, p_n) if p_n > 1 else np.array([p_from])
    speeds = np.linspace(v_from, v_to, v_n) if v_n > 1 else np.array([v_from])
    th = min(3.0, cell * 0.3)            # altura del texto de etiquetas
    lm = th * 4.5 if labels else 0.0     # margen izquierdo para etiquetas de potencia
    job, lbl = [], []
    for i, p in enumerate(powers):
        y = i * (cell + gap)
        for j, v in enumerate(speeds):
            x = lm + j * (cell + gap)
            if fill:
                polys = []
                ys = np.arange(y + interval / 2, y + cell, interval)
                for k, yy in enumerate(ys):
                    xa, xb = (x, x + cell) if k % 2 == 0 else (x + cell, x)
                    polys.append(np.array([[xa, yy], [xb, yy]]))
            else:
                polys = shape_polys("rect", x, y, x + cell, y + cell)
            job.append(VectorOp(Layer("#ff0000", True, int(round(v)), float(p), 1), polys))
        if labels:
            for t in text_to_polys(f"{p:g}%", "Sans Serif", th):
                lbl.append(t + [0, y + (cell - th) / 2])
    if labels:
        top = len(powers) * (cell + gap)
        for j, v in enumerate(speeds):
            x = lm + j * (cell + gap)
            txt = f"{v / unit_div:g}"
            for t in text_to_polys(txt, "Sans Serif", th):
                lbl.append(t + [x, top])
        for t in text_to_polys(unit_label, "Sans Serif", th * 0.8):
            lbl.append(t + [0, top + th * 1.8])
        job.insert(0, VectorOp(Layer("#0000ff", True, int(lbl_speed), float(lbl_power), 1),
                               optimize_order(lbl)))
    return job


class CalibrationDialog(QtWidgets.QDialog):
    def __init__(self, main):
        super().__init__(main)
        self.main = main
        self.setWindowTitle("Calibración")
        self.setMinimumWidth(680)
        v = QtWidgets.QVBoxLayout(self)
        tabs = QtWidgets.QTabWidget()
        tabs.addTab(self._axes_tab(), "Ejes (pasos/mm)")
        tabs.addTab(self._test_tab(), "Test de material")
        v.addWidget(tabs)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
        bb.button(QtWidgets.QDialogButtonBox.Close).setText("Cerrar")
        bb.rejected.connect(self.reject)
        v.addWidget(bb)
        self.tabs = tabs
        self.update_axes()
        self.update_test_info()

    # ── Ejes ──
    def _axes_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        info = QtWidgets.QLabel(
            "1. Marca una línea (o mueve el cabezal) la distancia indicada.\n"
            "2. Mide con regla o calibrador lo que realmente recorrió.\n"
            "3. Escribe la medida y aplica el nuevo valor de pasos/mm.")
        info.setWordWrap(True)
        v.addWidget(info)
        self.axes = {}
        for axis, num in (("X", 100), ("Y", 101)):
            g = QtWidgets.QGroupBox(f"Eje {axis}  (${num})")
            f = QtWidgets.QGridLayout(g)
            cur = QtWidgets.QLabel()
            dist = QtWidgets.QDoubleSpinBox(minimum=10, maximum=400, value=100, decimals=1, suffix=" mm")
            meas = QtWidgets.QDoubleSpinBox(minimum=1, maximum=500, value=100, decimals=2, suffix=" mm")
            new = QtWidgets.QLabel("—")
            b_mark = QtWidgets.QPushButton("Marcar línea")
            b_mark.setToolTip("Graba una línea tenue (10 % de potencia) de la distancia indicada "
                              "desde la posición actual")
            b_move = QtWidgets.QPushButton("Solo mover")
            b_apply = QtWidgets.QPushButton(f"Aplicar ${num}")
            f.addWidget(QtWidgets.QLabel("Valor actual:"), 0, 0); f.addWidget(cur, 0, 1, 1, 2)
            f.addWidget(QtWidgets.QLabel("Distancia:"), 1, 0); f.addWidget(dist, 1, 1)
            f.addWidget(b_mark, 1, 2); f.addWidget(b_move, 1, 3)
            f.addWidget(QtWidgets.QLabel("Medida real:"), 2, 0); f.addWidget(meas, 2, 1)
            f.addWidget(QtWidgets.QLabel("Nuevo valor:"), 3, 0); f.addWidget(new, 3, 1)
            f.addWidget(b_apply, 3, 2, 1, 2)
            self.axes[axis] = dict(num=num, cur=cur, dist=dist, meas=meas, new=new, apply=b_apply)
            dist.valueChanged.connect(self.update_axes)
            meas.valueChanged.connect(self.update_axes)
            b_mark.clicked.connect(lambda _, a=axis: self.mark(a, True))
            b_move.clicked.connect(lambda _, a=axis: self.mark(a, False))
            b_apply.clicked.connect(lambda _, a=axis: self.apply(a))
            v.addWidget(g)
        b_read = QtWidgets.QPushButton("Leer configuración de la máquina ($$)")
        b_read.clicked.connect(lambda: (self.main.cmd("$$"), QtCore.QTimer.singleShot(800, self.update_axes)))
        v.addWidget(b_read)
        v.addStretch(1)
        return w

    def _steps(self, num):
        try:
            return float(self.main.grbl_settings.get(num, ""))
        except ValueError:
            return None

    def update_axes(self):
        for a in self.axes.values():
            cur = self._steps(a["num"])
            a["cur"].setText(f"{cur:.3f} pasos/mm" if cur else "— (conecta la máquina)")
            if cur and a["meas"].value() > 0:
                nv = cur * a["dist"].value() / a["meas"].value()
                a["new"].setText(f"{nv:.3f} pasos/mm")
                a["value"] = nv
                a["apply"].setEnabled(self.main.link is not None)
            else:
                a["new"].setText("—")
                a["value"] = None
                a["apply"].setEnabled(False)

    def mark(self, axis, burn):
        if self.main.link is None:
            QtWidgets.QMessageBox.information(self, APP_NAME, "Conecta la máquina primero.")
            return
        d = self.axes[axis]["dist"].value()
        if burn:
            S = int(0.10 * self.main.cfg.smax)
            lines = ["G21", "G91", "M4 S0", f"G1 {axis}{d:.3f} S{S} F1000", "M5 S0", "G90"]
        else:
            lines = [f"$J=G91 G21 {axis}{d:.3f} F2000"]
        self.main.link.send_lines(lines)

    def apply(self, axis):
        a = self.axes[axis]
        if not a.get("value"):
            return
        r = QtWidgets.QMessageBox.question(
            self, APP_NAME, f"¿Guardar ${a['num']}={a['value']:.3f} en la máquina?")
        if r == QtWidgets.QMessageBox.Yes:
            self.main.cmd(f"${a['num']}={a['value']:.3f}")
            self.main.cmd("$$")
            QtCore.QTimer.singleShot(800, self.update_axes)

    # ── Test de material ──
    def _test_tab(self):
        w = QtWidgets.QWidget()
        f = QtWidgets.QGridLayout(w)
        m = self.main
        self.t_pfrom = QtWidgets.QDoubleSpinBox(minimum=1, maximum=100, value=20, suffix=" %")
        self.t_pto = QtWidgets.QDoubleSpinBox(minimum=1, maximum=100, value=100, suffix=" %")
        self.t_pn = QtWidgets.QSpinBox(minimum=1, maximum=20, value=5)
        self.t_vfrom = m.make_speed_spin(300)
        self.t_vto = m.make_speed_spin(3000)
        self.t_vn = QtWidgets.QSpinBox(minimum=1, maximum=20, value=5)
        self.t_cell = QtWidgets.QDoubleSpinBox(minimum=3, maximum=50, value=8, suffix=" mm")
        self.t_gap = QtWidgets.QDoubleSpinBox(minimum=0.5, maximum=20, value=2, suffix=" mm")
        self.t_mode = QtWidgets.QComboBox()
        self.t_mode.addItems(["Relleno", "Contorno"])
        self.t_mode.setToolTip("Relleno: prueba de grabado.  Contorno: prueba de corte/marcado.")
        self.t_int = QtWidgets.QDoubleSpinBox(minimum=0.05, maximum=1, value=0.1, decimals=2,
                                              singleStep=0.05, suffix=" mm")
        self.t_labels = QtWidgets.QCheckBox("Sí")
        self.t_labels.setChecked(True)
        self.t_lp = QtWidgets.QDoubleSpinBox(minimum=1, maximum=100, value=30, suffix=" %")
        self.t_lv = m.make_speed_spin(1500)
        rows = [("Potencia de:", self.t_pfrom, "a:", self.t_pto, "pasos:", self.t_pn),
                ("Velocidad de:", self.t_vfrom, "a:", self.t_vto, "pasos:", self.t_vn),
                ("Celda:", self.t_cell, "separación:", self.t_gap, None, None),
                ("Tipo:", self.t_mode, "intervalo:", self.t_int, None, None),
                ("Etiquetas:", self.t_labels, "potencia:", self.t_lp, "vel.:", self.t_lv)]
        for r, row in enumerate(rows):
            for c in range(0, 6, 2):
                if row[c] is None:
                    continue
                f.addWidget(QtWidgets.QLabel(row[c]), r, c)
                f.addWidget(row[c + 1], r, c + 1)
        for c in (1, 3, 5):
            f.setColumnStretch(c, 1)
        self.t_info = QtWidgets.QLabel()
        self.t_info.setWordWrap(True)
        f.addWidget(self.t_info, len(rows), 0, 1, 6)
        h = QtWidgets.QHBoxLayout()
        b_frame = QtWidgets.QPushButton("Encuadrar")
        b_send = QtWidgets.QPushButton("▶ Grabar en el láser")
        b_exp = QtWidgets.QPushButton("Exportar G-code")
        b_frame.clicked.connect(lambda: self.main.frame_custom_job(self.build()))
        b_send.clicked.connect(lambda: self.main.send_custom_job(self.build(), "Test de material"))
        b_exp.clicked.connect(lambda: self.main.export_custom_job(self.build()))
        h.addWidget(b_frame); h.addWidget(b_send); h.addWidget(b_exp)
        f.addLayout(h, len(rows) + 1, 0, 1, 6)
        nota = QtWidgets.QLabel("Se graba con la esquina inferior izquierda en la posición actual del "
                                "cabezal. Filas = potencia, columnas = velocidad.")
        nota.setWordWrap(True)
        f.addWidget(nota, len(rows) + 2, 0, 1, 6)
        f.setRowStretch(len(rows) + 3, 1)
        for wdg in (self.t_pfrom, self.t_pto, self.t_pn, self.t_vfrom, self.t_vto, self.t_vn,
                    self.t_cell, self.t_gap, self.t_int, self.t_lp, self.t_lv):
            wdg.valueChanged.connect(self.update_test_info)
        self.t_mode.currentIndexChanged.connect(self.update_test_info)
        self.t_labels.toggled.connect(self.update_test_info)
        return w

    def build(self):
        m = self.main
        return material_test_job(
            self.t_pfrom.value(), self.t_pto.value(), self.t_pn.value(),
            m.sp_from_disp(self.t_vfrom.value()), m.sp_from_disp(self.t_vto.value()), self.t_vn.value(),
            self.t_cell.value(), self.t_gap.value(), self.t_mode.currentIndex() == 0,
            self.t_int.value(), self.t_labels.isChecked(), self.t_lp.value(),
            m.sp_from_disp(self.t_lv.value()), f"vel {m.speed_unit}", 60.0 if m.per_sec else 1.0)

    def update_test_info(self):
        self.t_int.setEnabled(self.t_mode.currentIndex() == 0)
        job = self.build()
        mn, mx = job_bounds(job)
        t = estimate_time(job, self.main.cfg.rapid)
        self.t_info.setText(f"Tamaño total: {mx[0] - mn[0]:.1f} × {mx[1] - mn[1]:.1f} mm   ·   "
                            f"Tiempo aprox.: {int(t // 60)} min {int(t % 60)} s")


# ════════════════════════════════════════════════════════════════════════
#  DIÁLOGO DE CONFIGURACIÓN
# ════════════════════════════════════════════════════════════════════════
class MachinesDialog(QtWidgets.QDialog):
    """Gestor de máquinas (camas), como el gestor de impresoras de un slicer."""

    def __init__(self, cfg, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Máquinas")
        self.cfg = cfg
        self.ms = [dict(m) for m in cfg.machines()]
        self.active = cfg.active_id
        self.resize(680, 420)
        h = QtWidgets.QHBoxLayout(self)
        left = QtWidgets.QVBoxLayout()
        self.lst = QtWidgets.QListWidget()
        left.addWidget(self.lst, 1)
        row = QtWidgets.QHBoxLayout()
        for txt, fn in (("Nueva", self.new), ("Duplicar", self.dup), ("Eliminar", self.delete)):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(fn)
            row.addWidget(b)
        left.addLayout(row)
        h.addLayout(left, 1)
        right = QtWidgets.QVBoxLayout()
        g = QtWidgets.QGroupBox("Datos de la máquina")
        f = QtWidgets.QFormLayout(g)
        self.name = QtWidgets.QLineEdit()
        self.name.setPlaceholderText("Ej.: Falcon taller")
        self.w = QtWidgets.QDoubleSpinBox(minimum=10, maximum=3000, suffix=" mm")
        self.h = QtWidgets.QDoubleSpinBox(minimum=10, maximum=3000, suffix=" mm")
        self.smax = QtWidgets.QSpinBox(minimum=1, maximum=100000)
        self.smax.setToolTip("Valor S que equivale al 100 % de potencia ($30 en GRBL)")
        self.rapid = QtWidgets.QSpinBox(minimum=100, maximum=100000, suffix=" mm/min")
        self.baud = QtWidgets.QComboBox()
        self.baud.addItems(["115200", "250000", "57600", "9600"])
        f.addRow("Nombre:", self.name)
        f.addRow("Ancho de cama (X):", self.w)
        f.addRow("Alto de cama (Y):", self.h)
        f.addRow("Potencia máxima S ($30):", self.smax)
        f.addRow("Velocidad de viaje:", self.rapid)
        f.addRow("Baudios:", self.baud)
        nota = QtWidgets.QLabel("Ponle un nombre propio a cada máquina (por ejemplo «Falcon taller» y "
                                "«Falcon casa») para distinguir equipos del mismo modelo. Cada máquina "
                                "guarda sus propios parámetros de capas. El origen (0,0) es la esquina "
                                "inferior izquierda.")
        nota.setWordWrap(True)
        nota.setEnabled(False)
        f.addRow(nota)
        right.addWidget(g)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        bb.button(QtWidgets.QDialogButtonBox.Cancel).setText("Cancelar")
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        right.addStretch(1)
        right.addWidget(bb)
        h.addLayout(right, 2)
        self._cur = None
        self.lst.currentRowChanged.connect(self._select)
        for w in (self.w, self.h, self.smax, self.rapid):
            w.valueChanged.connect(self._store)
        self.name.textEdited.connect(self._store)
        self.baud.currentTextChanged.connect(self._store)
        self._fill()

    def _fill(self, sel=None):
        self.lst.blockSignals(True)
        self.lst.clear()
        for m in self.ms:
            self.lst.addItem(m["name"] + ("   (esta cama)" if m["id"] == self.active else ""))
        self.lst.blockSignals(False)
        idx = sel if sel is not None else next(
            (i for i, m in enumerate(self.ms) if m["id"] == self.active), 0)
        self._cur = None
        self.lst.setCurrentRow(idx)
        self._select(idx)

    def _select(self, i):
        if not (0 <= i < len(self.ms)):
            return
        self._cur = None
        m = self.ms[i]
        self.name.setText(m["name"])
        self.w.setValue(float(m["bed_w"]))
        self.h.setValue(float(m["bed_h"]))
        self.smax.setValue(int(m["smax"]))
        self.rapid.setValue(int(m["rapid"]))
        self.baud.setCurrentText(str(m["baud"]))
        self._cur = i

    def _store(self, *a):
        if self._cur is None:
            return
        m = self.ms[self._cur]
        m.update(name=self.name.text().strip() or "Máquina", bed_w=self.w.value(), bed_h=self.h.value(),
                 smax=self.smax.value(), rapid=self.rapid.value(), baud=int(self.baud.currentText()))
        it = self.lst.item(self._cur)
        if it:
            it.setText(m["name"] + ("   (esta cama)" if m["id"] == self.active else ""))

    def _new_id(self):
        import uuid
        return uuid.uuid4().hex[:10]

    def new(self):
        self.ms.append(dict(id=self._new_id(), name="Nueva máquina", bed_w=300.0, bed_h=300.0,
                            smax=1000, rapid=6000, baud=115200))
        self._fill(len(self.ms) - 1)

    def dup(self):
        if self._cur is None:
            return
        m = dict(self.ms[self._cur])
        m["id"] = self._new_id()
        m["name"] += " (copia)"
        m["copy_profiles_from"] = self.ms[self._cur]["id"]
        self.ms.append(m)
        self._fill(len(self.ms) - 1)

    def delete(self):
        if self._cur is None or len(self.ms) < 2:
            return
        m = self.ms[self._cur]
        r = QtWidgets.QMessageBox.question(self, APP_NAME, f"¿Eliminar la máquina «{m['name']}»?")
        if r != QtWidgets.QMessageBox.Yes:
            return
        self.ms.pop(self._cur)
        if m["id"] == self.active:
            self.active = self.ms[0]["id"]
        self._fill(0)

    def save(self):
        for m in self.ms:
            src = m.pop("copy_profiles_from", None)
            if src:
                self.cfg.set_json(f"layer_profiles_{m['id']}",
                                  self.cfg.get_json(f"layer_profiles_{src}", {}))
        self.cfg.set_machines(self.ms)
        self.cfg.set_active(self.active)


# ════════════════════════════════════════════════════════════════════════
#  VENTANA PRINCIPAL
# ════════════════════════════════════════════════════════════════════════
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(f"{APP_NAME} {APP_VERSION} — Creality Falcon 5W (GRBL)")
        self.resize(1350, 850)
        self.cfg = Config()
        self.layers = []            # lista ordenada de Layer
        self.link = None
        self.status = {"state": "Desconectado", "wpos": [0, 0, 0]}
        self.grbl_settings = {}
        self.preview_item = None
        self._updating = False
        self._est_timer = QtCore.QTimer(self, singleShot=True, interval=300)
        self._est_timer.timeout.connect(self.update_estimate)
        self.project_path = None
        self._dirty = False
        self._undo = []           # historial de estados
        self._undo_i = -1
        self._restoring = False
        self._undo_timer = QtCore.QTimer(self, singleShot=True, interval=350)
        self._undo_timer.timeout.connect(self.push_undo)
        self._panel_timer = QtCore.QTimer(self, singleShot=True, interval=40)
        self._panel_timer.timeout.connect(self.refresh_transform_panel)
        self.speed_unit = self.cfg.speed_unit if self.cfg.speed_unit in ("mm/min", "mm/s") else "mm/min"
        self.current_color = "#000000"
        # perfiles de capa guardados: {color: {speed, power, passes}}
        self.layer_store = {}
        for c, d in self.cfg.get_json(f"layer_profiles_{self.cfg.active_id}", {}).items():
            try:
                self.layer_store[c] = Layer(c, True, int(d["speed"]), float(d["power"]),
                                            int(d["passes"]), True, str(d.get("name", "")))
            except (KeyError, TypeError, ValueError):
                pass

        self.scene = QtWidgets.QGraphicsScene()
        self.canvas = Canvas(self.scene)
        central = QtWidgets.QWidget()
        cv = QtWidgets.QVBoxLayout(central)
        cv.setContentsMargins(0, 0, 0, 0)
        cv.setSpacing(0)
        trow = QtWidgets.QHBoxLayout()
        trow.setContentsMargins(0, 0, 0, 0)
        self.plate_tabs = QtWidgets.QTabBar()
        self.plate_tabs.setTabsClosable(True)
        self.plate_tabs.setMovable(True)
        self.plate_tabs.setExpanding(False)
        self.plate_tabs.setDocumentMode(True)
        self.plate_tabs.setToolTip("Hojas de trabajo: cada una puede tener varias camas.\n"
                                   "Doble clic para renombrar.")
        b_new = QtWidgets.QToolButton()
        b_new.setText("＋ Nueva hoja")
        b_new.setToolTip("Nueva hoja (pestaña) de trabajo  [Ctrl+T]")
        b_new.setAutoRaise(True)
        b_new.clicked.connect(lambda: self.new_plate())
        trow.addWidget(self.plate_tabs)
        trow.addWidget(b_new)
        trow.addStretch(1)
        b_bed = QtWidgets.QToolButton()
        b_bed.setText("＋ Agregar cama a esta hoja")
        b_bed.setAutoRaise(True)
        b_bed.setToolTip("Agrega otra cama (espacio de trabajo) junto a las demás de esta hoja")
        b_bed.clicked.connect(lambda: self.add_bed())
        mrow = QtWidgets.QHBoxLayout()
        mrow.setContentsMargins(6, 2, 6, 2)
        lbl = QtWidgets.QLabel("Máquina de esta cama: ")
        self.lbl_plate_machine = lbl
        fb = lbl.font()
        fb.setBold(True)
        lbl.setFont(fb)
        self.cmb_machine = QtWidgets.QComboBox()
        self.cmb_machine.setMinimumWidth(200)
        self.cmb_machine.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToContents)
        self.cmb_machine.setToolTip("Máquina de la cama activa: define el área de trabajo, la potencia "
                                    "máxima y los perfiles de capa.\nCada cama puede usar una máquina "
                                    "distinta; el G-code de cada cama se genera para la suya.")
        self.cmb_machine.currentIndexChanged.connect(self.switch_machine)
        b_m = QtWidgets.QToolButton()
        b_m.setText("⚙")
        b_m.setAutoRaise(True)
        b_m.setToolTip("Gestionar máquinas: agregar, renombrar, duplicar, eliminar")
        b_m.clicked.connect(self.open_settings)
        mrow.addWidget(lbl)
        mrow.addWidget(self.cmb_machine)
        mrow.addWidget(b_m)
        mrow.addStretch(1)
        mrow.addWidget(b_bed)
        cv.addLayout(trow)
        cv.addLayout(mrow)
        cv.addWidget(self.canvas, 1)
        self.setCentralWidget(central)
        # pestañas = hojas; cada hoja tiene una o varias camas visibles a la vez
        self.plates = [dict(name="Hoja 1", state=None, undo=None, undo_i=-1, bed_i=0,
                            beds=[self._new_bed_dict("Cama 1", self.cfg.active_id)])]
        self.plate_i = 0
        self.plate_tabs.addTab("Hoja 1")
        self._fill_machine_combo()
        self.plate_tabs.currentChanged.connect(self.switch_plate)
        self.plate_tabs.tabCloseRequested.connect(self.close_plate)
        self.plate_tabs.tabMoved.connect(self._plate_moved)
        self.plate_tabs.tabBarDoubleClicked.connect(self.rename_plate)
        self.canvas.sig_mouse.connect(
            lambda x, y: self.lbl_mouse.setText(
                f"X {x - self.bed['ox']:7.1f}   Y {y - self.bed['oy']:7.1f} mm   ({self.bed['name']})"))
        self.canvas.sig_files.connect(self.import_files)
        self.canvas.sig_shape.connect(self.create_shape)
        self.canvas.sig_text.connect(self.insert_text)
        self.canvas.sig_tool_done.connect(lambda: self.set_tool("select"))
        self.scene.selectionChanged.connect(lambda: self._panel_timer.start())
        self.head_item = None
        self.bed_items = []
        self.draw_bed()

        self._build_toolbar()
        self._build_tool_palette()
        self._build_transform_palette()
        self._build_color_palette()
        self._build_side_panel()
        self._build_console()
        self.set_connected_ui(False)
        self.lbl_mouse = QtWidgets.QLabel()
        self.lbl_state = QtWidgets.QLabel("Desconectado")
        self.statusBar().addWidget(self.lbl_mouse)
        self.cmb_unit = QtWidgets.QComboBox()
        self.cmb_unit.addItems(["mm/min", "mm/s"])
        self.cmb_unit.setCurrentText(self.speed_unit)
        self.cmb_unit.setToolTip("Unidad de velocidad")
        self.cmb_unit.currentTextChanged.connect(self.set_speed_unit)
        self.statusBar().addPermanentWidget(QtWidgets.QLabel("Velocidad en:"))
        self.statusBar().addPermanentWidget(self.cmb_unit)
        self.statusBar().addPermanentWidget(self.lbl_state)
        self.apply_theme(self.cfg.dark)
        self.push_undo()            # estado inicial (vacío)
        self._update_title()

        QtWidgets.QShortcut(QtGui.QKeySequence.Delete, self, self.delete_selected)
        QtWidgets.QShortcut(QtGui.QKeySequence.SelectAll, self, self.select_all)
        self.canvas.sig_cut_point.connect(self.cut_at_point)
        self.canvas.sig_context.connect(self.context_menu)
        self.canvas.sig_bed_context.connect(self.bed_context_menu)
        self.canvas.sig_zoom.connect(self._update_bed_checks)
        self.canvas.sig_click.connect(
            lambda x, y: QtCore.QTimer.singleShot(0, lambda: self.set_active_bed(self.bed_index_at(x, y))))
        self.canvas.get_sel = self.editable
        self.canvas.get_locked = lambda: [i for i in self.selected_items() if i.locked]
        self.canvas.get_rect = self.selection_rect
        self.canvas.keep_ratio = lambda: self.chk_lock.isChecked()
        self.canvas.sig_resize_info.connect(
            lambda w, h: self.statusBar().showMessage(f"Tamaño: {w:.2f} × {h:.2f} mm", 1500))
        self.canvas.sig_cut_line.connect(self.cut_along_line)
        self.canvas.sig_rotate.connect(self.rotate_selection)
        self.canvas.sig_rotate_info.connect(
            lambda a: self.statusBar().showMessage(f"Girando: {a:+.1f}°   (Shift: de 15 en 15°)", 1500))
        QtCore.QTimer.singleShot(0, self.fit_view)

    # ───────────────────────── interfaz ─────────────────────────
    def _build_toolbar(self):
        """Menú completo arriba + barra con las acciones más usadas."""
        st = self.style()
        mb = self.menuBar()
        tb = self.addToolBar("Principal")
        tb.setMovable(False)
        tb.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)

        def act(menu, text, slot, icon=None, shortcut=None, bar=False, checkable=False):
            a = QtWidgets.QAction(text, self)
            if icon is not None:
                a.setIcon(st.standardIcon(icon))
            if shortcut:
                a.setShortcut(shortcut)
            a.setCheckable(checkable)
            a.triggered.connect(slot)
            menu.addAction(a)
            if bar:
                tb.addAction(a)
            return a

        m = mb.addMenu("&Archivo")
        a_open = act(m, "Abrir…", self.open_dialog, QtWidgets.QStyle.SP_DialogOpenButton, "Ctrl+O", True)
        a_save = act(m, "Guardar proyecto", self.save_project, None, "Ctrl+S", True)
        a_save.setIcon(make_tool_icon("save"))
        act(m, "Guardar proyecto como…", lambda: self.save_project(ask=True), None, "Ctrl+Shift+S")
        m.addSeparator()
        act(m, "Exportar G-code…", self.export_gcode, QtWidgets.QStyle.SP_DialogSaveButton, "Ctrl+E", True)
        act(m, "Exportar todas las camas…", self.export_all_plates, None, "Ctrl+Shift+E")
        m.addSeparator()
        act(m, "Nueva cama", lambda: self.new_plate(), None, "Ctrl+T")
        m.addSeparator()
        act(m, "Salir", self.close, None, "Ctrl+Q")
        tb.addSeparator()

        m = mb.addMenu("&Editar")
        self.act_undo = act(m, "Deshacer", self.undo, None, None, True)
        self.act_undo.setIcon(make_tool_icon("undo"))
        self.act_undo.setShortcuts([QtGui.QKeySequence("Ctrl+Z")])
        self.act_redo = act(m, "Rehacer", self.redo, None, None, True)
        self.act_redo.setIcon(make_tool_icon("redo"))
        self.act_redo.setShortcuts([QtGui.QKeySequence("Ctrl+Y"), QtGui.QKeySequence("Ctrl+Shift+Z")])
        tb.addSeparator()
        m.addSeparator()
        act(m, "Seleccionar todo", self.select_all, None, None)
        act(m, "Cortar", self.cut_selected, None, "Ctrl+X")
        act(m, "Copiar", self.copy_selected, None, "Ctrl+C")
        act(m, "Pegar", lambda: self.paste(), None, "Ctrl+V")
        m.addSeparator()
        act(m, "Duplicar", self.duplicate_selected, None, "Ctrl+D")
        a = act(m, "Patrón (repetir)…", self.pattern_selected, None, "Ctrl+Shift+D")
        a.setIcon(make_tool_icon("pattern_grid"))
        act(m, "Eliminar", self.delete_selected, QtWidgets.QStyle.SP_TrashIcon, None)
        m.addSeparator()
        act(m, "Agrupar", self.group_selected, None, "Ctrl+G")
        act(m, "Desagrupar", self.ungroup_selected, None, "Ctrl+Shift+G")
        m.addSeparator()
        act(m, "Bloquear", lambda: self.lock_selected(True), None, "Ctrl+L")
        act(m, "Desbloquear", lambda: self.lock_selected(False), None, "Ctrl+Shift+L")
        m.addSeparator()
        act(m, "Rotar 90° antihorario", lambda: self.rotate_selection(90), None, None)
        act(m, "Rotar 90° horario", lambda: self.rotate_selection(-90), None, None)
        act(m, "Simetría horizontal", lambda: self.mirror_selection(True), None, None)
        act(m, "Simetría vertical", lambda: self.mirror_selection(False), None, None)
        act(m, "Centrar en la cama", self.center_selected, None, None)
        tb.addSeparator()

        for a, tip in ((a_open, "Abrir (Ctrl+O)"), (a_save, "Guardar proyecto (Ctrl+S)"),
                       (self.act_undo, "Deshacer (Ctrl+Z)"), (self.act_redo, "Rehacer (Ctrl+Y)")):
            a.setToolTip(tip)
            b = tb.widgetForAction(a)
            if b is not None:
                b.setToolButtonStyle(Qt.ToolButtonIconOnly)

        m = mb.addMenu("&Ver")
        self.act_preview = act(m, "Vista previa…", self.open_preview, None, "Ctrl+P", True)
        act(m, "Ajustar vista", self.fit_view, None, "Ctrl+0", True)
        m.addSeparator()
        self.act_dark = act(m, "Modo oscuro", lambda on: self.apply_theme(on, save=True), None, None,
                            False, True)
        tb.addSeparator()

        m = mb.addMenu("&Herramientas")
        act(m, "Calibración…", self.open_calibration, None, None, True)
        act(m, "Máquinas (camas)…", self.open_settings, None, None)
        m.addSeparator()
        act(m, "Buscar actualizaciones", self.check_updates, None, None)

    def _build_side_panel(self):
        dock = QtWidgets.QDockWidget("Panel", self)
        dock.setFeatures(QtWidgets.QDockWidget.NoDockWidgetFeatures)
        tabs = QtWidgets.QTabWidget()

        def scrolled(widget):
            sa = QtWidgets.QScrollArea()
            sa.setWidgetResizable(True)
            sa.setFrameShape(QtWidgets.QFrame.NoFrame)
            sa.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
            sa.setWidget(widget)
            return sa
        tabs.addTab(scrolled(self._build_layers_tab()), "Diseño y capas")
        tabs.addTab(scrolled(self._build_laser_tab()), "Láser")
        dock.setWidget(tabs)
        dock.setMinimumWidth(430)
        self.addDockWidget(Qt.RightDockWidgetArea, dock)

    def _build_layers_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)

        # Transformación del objeto seleccionado
        g = QtWidgets.QGroupBox("Objeto seleccionado")
        f = QtWidgets.QGridLayout(g)
        self.sp_x = QtWidgets.QDoubleSpinBox(minimum=-2000, maximum=2000, decimals=2, suffix=" mm")
        self.sp_y = QtWidgets.QDoubleSpinBox(minimum=-2000, maximum=2000, decimals=2, suffix=" mm")
        self.sp_w = QtWidgets.QDoubleSpinBox(minimum=0.1, maximum=5000, decimals=2, suffix=" mm")
        self.sp_h = QtWidgets.QDoubleSpinBox(minimum=0.1, maximum=5000, decimals=2, suffix=" mm")
        self.chk_lock = QtWidgets.QCheckBox("Mantener proporción")
        self.chk_lock.setChecked(True)
        self.chk_lock.setToolTip("Activado: al cambiar ancho o alto, el otro se ajusta solo.\n"
                                 "Desactivado: ancho y alto se escalan por separado.")
        f.addWidget(QtWidgets.QLabel("X:"), 0, 0); f.addWidget(self.sp_x, 0, 1)
        f.addWidget(QtWidgets.QLabel("Y:"), 0, 2); f.addWidget(self.sp_y, 0, 3)
        f.addWidget(QtWidgets.QLabel("Ancho:"), 1, 0); f.addWidget(self.sp_w, 1, 1)
        f.addWidget(QtWidgets.QLabel("Alto:"), 1, 2); f.addWidget(self.sp_h, 1, 3)
        self.sp_sx = QtWidgets.QDoubleSpinBox(minimum=0.1, maximum=10000, value=100, decimals=1,
                                              suffix=" %")
        self.sp_sy = QtWidgets.QDoubleSpinBox(minimum=0.1, maximum=10000, value=100, decimals=1,
                                              suffix=" %")
        self.sp_sx.setToolTip("Escala en X (horizontal)")
        self.sp_sy.setToolTip("Escala en Y (vertical)")
        f.addWidget(QtWidgets.QLabel("Escala X:"), 2, 0); f.addWidget(self.sp_sx, 2, 1)
        f.addWidget(QtWidgets.QLabel("Escala Y:"), 2, 2); f.addWidget(self.sp_sy, 2, 3)
        f.addWidget(self.chk_lock, 3, 0, 1, 2)
        self.sp_sx.setToolTip("Escala en X (horizontal). Escribe el % y pulsa Enter.")
        self.sp_sy.setToolTip("Escala en Y (vertical). Escribe el % y pulsa Enter.")
        for sp in (self.sp_sx, self.sp_sy):
            sp.setKeyboardTracking(False)
            sp.lineEdit().returnPressed.connect(self.scale_percent)

        def lock_changed(on):
            self.sp_sy.setEnabled(not on)
            if on:
                self.sp_sy.setValue(self.sp_sx.value())
        self.chk_lock.toggled.connect(lock_changed)
        self.sp_sx.valueChanged.connect(
            lambda v: self.sp_sy.setValue(v) if self.chk_lock.isChecked() else None)
        lock_changed(self.chk_lock.isChecked())
        self.b_rot = b_rot = QtWidgets.QPushButton("Rotar 90°")
        b_rot.clicked.connect(lambda: self.rotate_selection(self.rot_angle()))
        f.addWidget(b_rot, 4, 0, 1, 2)
        self._sync_rot_labels()
        self.lbl_obj = QtWidgets.QLabel("—")
        f.addWidget(self.lbl_obj, 4, 2, 1, 2)
        for sp in (self.sp_x, self.sp_y, self.sp_w, self.sp_h):
            sp.editingFinished.connect(self.apply_transform_panel)
        g.setEnabled(False)
        self.grp_obj = g
        v.addWidget(g)
        v.addWidget(self._build_image_group())

        # Tabla de capas
        g2 = QtWidgets.QGroupBox("Capas (de arriba hacia abajo; arrastra el color para reordenar)")
        v2 = QtWidgets.QVBoxLayout(g2)
        self.tbl = LayerTable(0, 6)
        self.tbl.sig_row_moved.connect(self.move_layer_to)
        self.tbl.setHorizontalHeaderLabels(["Capa", "Mostrar", "Salida", "Velocidad", "Pot. %", "Pas."])
        self.tbl.verticalHeader().setVisible(False)
        self.tbl.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.tbl.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        hh = self.tbl.horizontalHeader()
        hh.setSectionResizeMode(0, QtWidgets.QHeaderView.Stretch)      # número y nombre
        for col in (1, 2):
            hh.setSectionResizeMode(col, QtWidgets.QHeaderView.ResizeToContents)
        for col, wdt in ((3, 118), (4, 66), (5, 46)):
            hh.setSectionResizeMode(col, QtWidgets.QHeaderView.Fixed)
            hh.resizeSection(col, wdt)
        v2.addWidget(self.tbl)
        h = QtWidgets.QHBoxLayout()
        bs = QtWidgets.QPushButton("Seleccionar trazos de la capa")
        bs.setToolTip("Selecciona en el lienzo todos los trazos de la capa marcada")
        bs.clicked.connect(lambda: self.tbl.currentRow() >= 0 and
                           self.select_layer(self.layers[self.tbl.currentRow()].color))
        h.addWidget(bs)
        self.tbl.cellDoubleClicked.connect(
            lambda r, c: c == 0 and self.edit_layer(self.layers[r].color))
        v2.addLayout(h)
        tip = QtWidgets.QLabel(
            "Las imágenes se graban antes que las capas vectoriales. "
            "Consejo: graba/marca primero y corta al final. Haz una prueba en un retazo "
            "del material antes de cortar la pieza real.")
        tip.setWordWrap(True)
        tip.setEnabled(False)
        v2.addWidget(tip)
        v.addWidget(g2, 1)

        self.lbl_est = QtWidgets.QLabel("Tiempo estimado: —")
        v.addWidget(self.lbl_est)
        return w

    def _build_image_group(self):
        g = QtWidgets.QGroupBox("Grabado de imagen")
        f = QtWidgets.QGridLayout(g)
        self.img_enabled = QtWidgets.QCheckBox("Salida")
        self.img_enabled.setToolTip("Enviar esta imagen al láser")
        self.img_mode = QtWidgets.QComboBox()
        for k, t in IMAGE_MODES:
            self.img_mode.addItem(t, k)
        self.img_speed = self.make_speed_spin(3000)
        self.img_pmax = QtWidgets.QDoubleSpinBox(minimum=0, maximum=100, decimals=1, suffix=" %")
        self.img_pmin = QtWidgets.QDoubleSpinBox(minimum=0, maximum=100, decimals=1, suffix=" %")
        self.img_interval = QtWidgets.QDoubleSpinBox(minimum=0.03, maximum=1.0, decimals=3,
                                                     singleStep=0.01, suffix=" mm")
        self.img_passes = QtWidgets.QSpinBox(minimum=1, maximum=20)
        self.img_bright = QtWidgets.QSpinBox(minimum=-100, maximum=100, suffix=" %")
        self.img_contrast = QtWidgets.QSpinBox(minimum=-100, maximum=100, suffix=" %")
        self.img_threshold = QtWidgets.QSpinBox(minimum=1, maximum=254)
        self.img_invert = QtWidgets.QCheckBox("Invertir")
        self.img_bidir = QtWidgets.QCheckBox("Bidireccional")
        self.img_overscan = QtWidgets.QDoubleSpinBox(minimum=0, maximum=20, decimals=1, suffix=" mm")
        self.lbl_dpi = QtWidgets.QLabel()
        self.img_interval.setToolTip("Distancia entre líneas. 0.1 mm (≈254 DPI) va bien con la Falcon 5W.")
        self.img_overscan.setToolTip("Distancia extra a cada lado de la línea para acelerar y frenar. "
                                     "Deja ese espacio libre a los lados del trabajo.")
        rows = [("Modo:", self.img_mode, None, None),
                ("Velocidad:", self.img_speed, "Pasadas:", self.img_passes),
                ("Potencia máx.:", self.img_pmax, "Potencia mín.:", self.img_pmin),
                ("Intervalo:", self.img_interval, "", self.lbl_dpi),
                ("Brillo:", self.img_bright, "Contraste:", self.img_contrast),
                ("Umbral:", self.img_threshold, "Overscan:", self.img_overscan)]
        for r, (l1, w1, l2, w2) in enumerate(rows):
            f.addWidget(QtWidgets.QLabel(l1), r, 0)
            if w2 is None:
                f.addWidget(w1, r, 1, 1, 3)
            else:
                f.addWidget(w1, r, 1)
                f.addWidget(QtWidgets.QLabel(l2), r, 2)
                f.addWidget(w2, r, 3)
        h = QtWidgets.QHBoxLayout()
        for cb in (self.img_enabled, self.img_invert, self.img_bidir):
            h.addWidget(cb)
        f.addLayout(h, len(rows), 0, 1, 4)
        for w in (self.img_speed, self.img_pmax, self.img_pmin, self.img_interval, self.img_passes,
                  self.img_bright, self.img_contrast, self.img_threshold, self.img_overscan):
            w.valueChanged.connect(self.on_image_settings_changed)
        for w in (self.img_enabled, self.img_invert, self.img_bidir):
            w.toggled.connect(self.on_image_settings_changed)
        self.img_mode.currentIndexChanged.connect(self.on_image_settings_changed)
        self._img_timer = QtCore.QTimer(self, singleShot=True, interval=250)
        self._img_timer.timeout.connect(self.refresh_dirty_images)
        self._updating_img = False
        g.setVisible(False)
        self.grp_img = g
        return g

    def refresh_image_panel(self):
        sel = self.selected_items()
        img = sel[0] if len(sel) == 1 and isinstance(sel[0], ImageItem) else None
        self.grp_img.setVisible(img is not None)
        if img is None:
            return
        s = img.settings
        self._updating_img = True
        self.img_enabled.setChecked(s.enabled)
        self.img_mode.setCurrentIndex([k for k, _ in IMAGE_MODES].index(s.mode))
        self.img_speed.setValue(self.sp_to_disp(s.speed))
        self.img_pmax.setValue(s.pmax)
        self.img_pmin.setValue(s.pmin)
        self.img_interval.setValue(s.interval)
        self.img_passes.setValue(s.passes)
        self.img_bright.setValue(s.brightness)
        self.img_contrast.setValue(s.contrast)
        self.img_threshold.setValue(s.threshold)
        self.img_invert.setChecked(s.invert)
        self.img_bidir.setChecked(s.bidir)
        self.img_overscan.setValue(s.overscan)
        self._updating_img = False
        self._update_image_widgets()

    def _update_image_widgets(self):
        mode = self.img_mode.currentData()
        self.img_pmin.setEnabled(mode == "gris")
        self.img_threshold.setEnabled(mode == "umbral")
        self.lbl_dpi.setText(f"≈ {25.4 / self.img_interval.value():.0f} DPI")

    def on_image_settings_changed(self, *args):
        self._update_image_widgets()
        if self._updating_img:
            return
        sel = self.selected_items()
        if len(sel) != 1 or not isinstance(sel[0], ImageItem):
            return
        s = sel[0].settings
        s.enabled = self.img_enabled.isChecked()
        s.mode = self.img_mode.currentData()
        s.speed = self.sp_from_disp(self.img_speed.value())
        s.pmax = self.img_pmax.value()
        s.pmin = self.img_pmin.value()
        s.interval = self.img_interval.value()
        s.passes = self.img_passes.value()
        s.brightness = self.img_bright.value()
        s.contrast = self.img_contrast.value()
        s.threshold = self.img_threshold.value()
        s.invert = self.img_invert.isChecked()
        s.bidir = self.img_bidir.isChecked()
        s.overscan = self.img_overscan.value()
        sel[0].dirty = True
        self._undo_timer.start()
        d = {k: v for k, v in s.__dict__.items() if k != "enabled"}
        self.cfg.set_json("image_defaults", d)
        self._img_timer.start()

    def refresh_dirty_images(self):
        for it in self.image_items():
            if it.dirty:
                it.refresh()
        self.update_estimate()

    def _build_laser_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)

        # Conexión
        g = QtWidgets.QGroupBox("Conexión")
        h = QtWidgets.QHBoxLayout(g)
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setMinimumWidth(150)
        b_ref = QtWidgets.QPushButton("↻")
        b_ref.setFixedWidth(32)
        b_ref.clicked.connect(self.refresh_ports)
        self.btn_conn = QtWidgets.QPushButton("Conectar")
        self.btn_conn.clicked.connect(self.toggle_connection)
        h.addWidget(self.cmb_port, 1); h.addWidget(b_ref); h.addWidget(self.btn_conn)
        v.addWidget(g)
        self.refresh_ports()

        # Estado
        g = QtWidgets.QGroupBox("Estado")
        f = QtWidgets.QFormLayout(g)
        self.lbl_grbl = QtWidgets.QLabel("—")
        self.lbl_pos = QtWidgets.QLabel("—")
        f.addRow("Estado:", self.lbl_grbl)
        f.addRow("Posición (trabajo):", self.lbl_pos)
        v.addWidget(g)

        # Jog
        g = QtWidgets.QGroupBox("Mover cabezal")
        grid = QtWidgets.QGridLayout(g)
        self.cmb_step = QtWidgets.QComboBox()
        self.cmb_step.addItems(["0.1", "1", "5", "10", "50", "100"])
        self.cmb_step.setCurrentText("10")
        self.sp_jogf = self.make_speed_spin(3000)
        def jb(t, dx, dy):
            b = QtWidgets.QPushButton(t)
            b.setFixedSize(52, 40)
            b.clicked.connect(lambda: self.jog(dx, dy))
            return b
        grid.addWidget(jb("▲ Y+", 0, 1), 0, 1)
        grid.addWidget(jb("◀ X-", -1, 0), 1, 0)
        grid.addWidget(jb("X+ ▶", 1, 0), 1, 2)
        grid.addWidget(jb("▼ Y-", 0, -1), 2, 1)
        b_stopjog = QtWidgets.QPushButton("■")
        b_stopjog.setFixedSize(52, 40)
        b_stopjog.setToolTip("Cancelar movimiento")
        b_stopjog.clicked.connect(lambda: self.link and self.link.realtime(b"\x85"))
        grid.addWidget(b_stopjog, 1, 1)
        grid.addWidget(QtWidgets.QLabel("Paso (mm):"), 0, 3)
        grid.addWidget(self.cmb_step, 0, 4)
        grid.addWidget(QtWidgets.QLabel("Velocidad:"), 1, 3)
        grid.addWidget(self.sp_jogf, 1, 4)
        v.addWidget(g)

        g = QtWidgets.QGroupBox("Máquina")
        grid = QtWidgets.QGridLayout(g)
        def mb(t, slot, tip=""):
            b = QtWidgets.QPushButton(t)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            return b
        grid.addWidget(mb("Fijar origen aquí", lambda: self.cmd("G10 L20 P1 X0 Y0"),
                          "La posición actual pasa a ser X0 Y0 de trabajo"), 0, 0)
        grid.addWidget(mb("Ir a origen", lambda: self.cmd("G90 G0 X0 Y0")), 0, 1)
        grid.addWidget(mb("Home ($H)", lambda: self.cmd("$H"),
                          "Solo si tu máquina tiene finales de carrera"), 1, 0)
        grid.addWidget(mb("Desbloquear ($X)", lambda: self.cmd("$X")), 1, 1)
        v.addWidget(g)

        # Trabajo
        g = QtWidgets.QGroupBox("Trabajo")
        vv = QtWidgets.QVBoxLayout(g)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel("Iniciar desde:"))
        self.cmb_start = QtWidgets.QComboBox()
        self.cmb_start.addItems(["Posición actual (esquina inf. izq.)",
                                 "Coordenadas absolutas (como en la cama)"])
        h.addWidget(self.cmb_start, 1)
        vv.addLayout(h)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel("Fuera de la cama:"))
        self.cmb_outside = QtWidgets.QComboBox()
        self.cmb_outside.addItem("Recortar: hacer solo la parte de adentro", "clip")
        self.cmb_outside.addItem("Omitir el trazo completo", "skip")
        self.cmb_outside.setToolTip("Qué hacer con los trazos o imágenes que salen en parte de la cama.\n"
                                    "Lo que está totalmente fuera nunca se envía.")
        self.cmb_outside.setCurrentIndex(max(0, self.cmb_outside.findData(self.outside_mode())))
        self.cmb_outside.currentIndexChanged.connect(
            lambda i: (self.cfg.set("outside_mode", self.cmb_outside.itemData(i)), self.on_items_changed()))
        h.addWidget(self.cmb_outside, 1)
        vv.addLayout(h)
        h = QtWidgets.QHBoxLayout()
        self.btn_frame = QtWidgets.QPushButton("Encuadrar")
        self.btn_frame.setToolTip("Recorre el contorno del trabajo con el láser apagado")
        self.btn_frame.clicked.connect(self.frame_job)
        self.btn_start = QtWidgets.QPushButton("▶ Iniciar")
        self.btn_start.setStyleSheet("font-weight:bold;")
        self.btn_start.clicked.connect(self.start_job)
        self.btn_pause = QtWidgets.QPushButton("❚❚ Pausar")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self.toggle_pause)
        h.addWidget(self.btn_frame); h.addWidget(self.btn_start); h.addWidget(self.btn_pause)
        vv.addLayout(h)
        self.btn_stop = QtWidgets.QPushButton("⬛  DETENER")
        self.btn_stop.setMinimumHeight(48)
        self.btn_stop.setStyleSheet("background:#c62828;color:white;font-size:16px;font-weight:bold;")
        self.btn_stop.clicked.connect(self.stop_job)
        vv.addWidget(self.btn_stop)
        self.progress = QtWidgets.QProgressBar()
        vv.addWidget(self.progress)
        v.addWidget(g)
        v.addStretch(1)
        return w

    def _build_console(self):
        dock = QtWidgets.QDockWidget("Consola", self)
        dock.setFeatures(QtWidgets.QDockWidget.DockWidgetClosable)
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(4, 4, 4, 4)
        self.console = QtWidgets.QPlainTextEdit(readOnly=True)
        self.console.setMaximumBlockCount(3000)
        self.console.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        self.cmd_edit = QtWidgets.QLineEdit()
        self.cmd_edit.setPlaceholderText("Comando GRBL ($$, $I, G0 X10 ...) y Enter")
        self.cmd_edit.returnPressed.connect(self.send_console)
        v.addWidget(self.console)
        v.addWidget(self.cmd_edit)
        dock.setWidget(w)
        self.addDockWidget(Qt.BottomDockWidgetArea, dock)
        dock.setMaximumHeight(200)
        self.console.setMinimumHeight(40)
        self.console_dock = dock
        QtCore.QTimer.singleShot(0, lambda: self.resizeDocks([dock], [120], Qt.Vertical))

    def log(self, text):
        self.console.appendPlainText(text)

    # ───────────────────────── unidades de velocidad ─────────────────────────
    @property
    def per_sec(self):
        return self.speed_unit == "mm/s"

    def sp_to_disp(self, v_mm_min):
        return v_mm_min / 60.0 if self.per_sec else float(v_mm_min)

    def sp_from_disp(self, v):
        return int(round(v * 60)) if self.per_sec else int(round(v))

    def _config_speed_spin(self, sp, v_mm_min):
        sp.blockSignals(True)
        if self.per_sec:
            sp.setDecimals(1); sp.setRange(0.2, 400); sp.setSingleStep(1); sp.setSuffix(" mm/s")
        else:
            sp.setDecimals(0); sp.setRange(10, 24000); sp.setSingleStep(100); sp.setSuffix(" mm/min")
        sp.setValue(self.sp_to_disp(v_mm_min))
        sp.blockSignals(False)

    def make_speed_spin(self, v_mm_min):
        sp = QtWidgets.QDoubleSpinBox()
        sp.setMinimumWidth(115)
        self._config_speed_spin(sp, v_mm_min)
        return sp

    def set_speed_unit(self, unit):
        jog = self.sp_from_disp(self.sp_jogf.value())
        self.speed_unit = unit
        self.cfg.set("speed_unit", unit)
        self._config_speed_spin(self.sp_jogf, jog)
        self.rebuild_layer_table()
        sel = self.selected_items()
        img = sel[0] if len(sel) == 1 and isinstance(sel[0], ImageItem) else None
        self._config_speed_spin(self.img_speed, img.settings.speed if img else 3000)
        self._update_color_buttons()
        self.log(f"Velocidades en {unit}.")

    # ───────────────────────── tema ─────────────────────────
    def theme(self):
        if getattr(self, "dark", False):
            return dict(canvas="#1b1b1b", bed="#2a2a2a", minor="#333333", major="#4a4a4a",
                        border="#8a8a8a")
        return dict(canvas="#d9d9d9", bed="#ffffff", minor="#eeeeee", major="#bdbdbd",
                    border="#616161")

    def apply_theme(self, dark, save=False):
        app = QtWidgets.QApplication.instance()
        self.dark = bool(dark)
        tb = getattr(app, "_cutcam_titlebar", None)
        if tb is None:
            tb = app._cutcam_titlebar = TitleBarTheme()
            app.installEventFilter(tb)
        tb.dark = self.dark
        QtCore.QTimer.singleShot(0, tb.apply_all)
        DesignItem.dark = self.dark
        app.setStyle("Fusion")
        if self.dark:
            p = QtGui.QPalette()
            c = QtGui.QColor
            p.setColor(QtGui.QPalette.Window, c("#2d2d30"))
            p.setColor(QtGui.QPalette.WindowText, c("#e6e6e6"))
            p.setColor(QtGui.QPalette.Base, c("#1e1e1e"))
            p.setColor(QtGui.QPalette.AlternateBase, c("#2a2a2a"))
            p.setColor(QtGui.QPalette.ToolTipBase, c("#3c3c3c"))
            p.setColor(QtGui.QPalette.ToolTipText, c("#e6e6e6"))
            p.setColor(QtGui.QPalette.Text, c("#e6e6e6"))
            p.setColor(QtGui.QPalette.Button, c("#3a3a3d"))
            p.setColor(QtGui.QPalette.ButtonText, c("#e6e6e6"))
            p.setColor(QtGui.QPalette.BrightText, c("#ff5252"))
            p.setColor(QtGui.QPalette.Link, c("#4fa3ff"))
            p.setColor(QtGui.QPalette.Highlight, c("#2f6fb7"))
            p.setColor(QtGui.QPalette.HighlightedText, c("#ffffff"))
            for role in (QtGui.QPalette.Text, QtGui.QPalette.ButtonText, QtGui.QPalette.WindowText):
                p.setColor(QtGui.QPalette.Disabled, role, c("#7a7a7a"))
            app.setPalette(p)
        else:
            app.setPalette(app.style().standardPalette())
        self.canvas.setBackgroundBrush(QtGui.QColor(self.theme()["canvas"]))
        self.draw_bed()
        for it in self.all_items():
            it.update()
        self.act_dark.blockSignals(True)
        self.act_dark.setChecked(self.dark)
        self.act_dark.blockSignals(False)
        self._update_color_buttons()
        if save:
            self.cfg.set("dark", "true" if self.dark else "false")

    # ───────────────────────── herramientas de dibujo ─────────────────────────
    TOOLS = [("select", "↖", "Seleccionar / mover", "V"),
             ("line", "╱", "Línea  (Shift = ángulos de 45°)", "L"),
             ("polyline", "⌇", "Polilínea: clic para cada punto; doble clic, Enter o clic derecho "
                               "para terminar; clic en el primer punto para cerrar", "P"),
             ("rect", "▭", "Rectángulo  (Shift = cuadrado)", "R"),
             ("ellipse", "◯", "Elipse  (Shift = círculo)", "E"),
             ("polygon", "⬡", "Polígono regular  (Shift = proporcional)", "G"),
             ("text", "T", "Texto: clic donde va el texto", "T"),
             ("cut", "✂", "Cortar (como las tijeras de Illustrator): clic sobre un trazo para "
                         "cortarlo en ese punto (un trazo cerrado necesita dos clics). "
                         "Arrastra una línea para cortar todos los trazos que cruce.", "C")]

    def _build_tool_palette(self):
        tb = QtWidgets.QToolBar("Herramientas", self)
        tb.setMovable(False)
        tb.setOrientation(Qt.Vertical)
        tb.setToolButtonStyle(Qt.ToolButtonTextOnly)
        f = tb.font()
        f.setPointSize(f.pointSize() + 5)
        tb.setFont(f)
        self.tool_group = QtWidgets.QActionGroup(self)
        self.tool_actions = {}
        for key, glyph, tip, sc in self.TOOLS:
            a = QtWidgets.QAction(glyph, self)
            a.setToolTip(f"{tip}   [{sc}]")
            a.setShortcut(sc)
            a.setCheckable(True)
            a.triggered.connect(lambda _, k=key: self.set_tool(k))
            self.tool_group.addAction(a)
            tb.addAction(a)
            self.tool_actions[key] = a
        self.tool_actions["select"].setChecked(True)
        tb.addSeparator()
        lab = QtWidgets.QLabel("Lados")
        lab.setAlignment(Qt.AlignCenter)
        self.sp_sides = QtWidgets.QSpinBox(minimum=3, maximum=60, value=6)
        self.sp_sides.setToolTip("Lados del polígono")
        self.sp_sides.valueChanged.connect(lambda v: setattr(self.canvas, "sides", v))
        # solo se muestran con la herramienta Polígono, justo debajo de su botón
        poly_act = self.tool_actions["polygon"]
        nxt = tb.actions()[tb.actions().index(poly_act) + 1]
        self.act_sides_lbl = tb.insertWidget(nxt, lab)
        self.act_sides = tb.insertWidget(nxt, self.sp_sides)
        self.act_sides_lbl.setVisible(False)
        self.act_sides.setVisible(False)
        self.addToolBar(Qt.LeftToolBarArea, tb)

    def set_tool(self, key):
        self.act_sides_lbl.setVisible(key == "polygon")
        self.act_sides.setVisible(key == "polygon")
        self._clear_cut_marker()
        self.canvas.set_tool(key)
        self.tool_actions[key].setChecked(True)
        self.canvas.setFocus()

    PALETTE = ["#000000", "#0000ff", "#ff0000", "#00a000", "#a0a000", "#ff8000",
               "#00a0a0", "#ff00ff", "#a0a0a0", "#0080ff", "#a000ff", "#804000",
               "#ff6699", "#008060", "#606000", "#8080ff", "#ff8080", "#80c000",
               "#c08000", "#606060"]

    def _build_color_palette(self):
        tb = QtWidgets.QToolBar("Colores", self)
        tb.setMovable(False)
        tb.addWidget(QtWidgets.QLabel("  Color / capa: "))
        self.color_buttons = {}
        for i, c in enumerate(self.PALETTE):
            b = QtWidgets.QToolButton()
            b.setFixedSize(34, 24)
            b.setText(f"{i:02d}")
            b.setToolTip(f"Capa {i:02d}  {c}\n"
                         "Clic: asigna esta capa a los trazos seleccionados (y es el color de dibujo)\n"
                         "Doble clic o clic derecho: parámetros de la capa")
            b.clicked.connect(lambda _, col=c: self.pick_color(col))
            b.setContextMenuPolicy(Qt.CustomContextMenu)
            b.customContextMenuRequested.connect(lambda _, col=c, btn=b: self.palette_menu(col, btn))
            b.installEventFilter(self)
            tb.addWidget(b)
            self.color_buttons[c] = b
        self.addToolBar(Qt.BottomToolBarArea, tb)
        self._update_color_buttons()

    def eventFilter(self, obj, ev):
        if ev.type() == QtCore.QEvent.MouseButtonDblClick and hasattr(self, "color_buttons"):
            for c, b in self.color_buttons.items():
                if b is obj:
                    self.edit_layer(c)
                    return True
        return super().eventFilter(obj, ev)

    def layer_label(self, color, with_hex=False):
        """'02 · MDF 3 mm corte' (número de la paleta + nombre)."""
        idx = self.PALETTE.index(color) if color in self.PALETTE else -1
        lay = self.layer_store.get(color)
        name = lay.name if lay and lay.name else ""
        num = f"{idx:02d}" if idx >= 0 else color
        if name:
            return f"{num} · {name}"
        return f"{num}  {color}" if (with_hex and idx >= 0) else num

    def rename_layer(self, color):
        lay = self.layer_for(color)
        name, ok = QtWidgets.QInputDialog.getText(
            self, "Nombre de la capa", f"Nombre para la capa {self.layer_label(color)}\n"
            "(por ejemplo: MDF 3 mm corte, Acrílico grabado…):", text=lay.name)
        if ok:
            lay.name = name.strip()
            self.layer_store[color] = lay
            self.save_layer_profiles()
            self.rebuild_layer_table()
            self._update_color_buttons()

    def palette_menu(self, color, btn):
        m = QtWidgets.QMenu(self)
        m.addAction("Parámetros de la capa…", lambda: self.edit_layer(color))
        m.addAction("Cambiar nombre…", lambda: self.rename_layer(color))
        m.addAction("Seleccionar sus trazos", lambda: self.select_layer(color))
        m.addAction("Asignar a la selección", lambda: self.pick_color(color))
        m.exec_(btn.mapToGlobal(QtCore.QPoint(0, 0)))

    def layer_for(self, color):
        for l in self.layers:
            if l.color == color:
                return l
        return self.layer_store.setdefault(color, Layer(color))

    def edit_layer(self, color):
        lay = self.layer_for(color)
        d = QtWidgets.QDialog(self)
        idx = self.PALETTE.index(color) if color in self.PALETTE else -1
        d.setWindowTitle(f"Capa {idx:02d}  {color}" if idx >= 0 else f"Capa {color}")
        f = QtWidgets.QFormLayout(d)
        nm = QtWidgets.QLineEdit(lay.name)
        nm.setPlaceholderText("Ej.: MDF 3 mm corte")
        sw = QtWidgets.QLabel()
        sw.setFixedHeight(18)
        sw.setStyleSheet(f"background:{color}; border-radius:3px;")
        en = QtWidgets.QCheckBox("Salida (se envía al láser)")
        en.setChecked(lay.enabled)
        sh = QtWidgets.QCheckBox("Mostrar en el lienzo")
        sh.setChecked(lay.show)
        sp = self.make_speed_spin(lay.speed)
        pw = QtWidgets.QDoubleSpinBox(minimum=0, maximum=100, decimals=1, value=lay.power, suffix=" %")
        ps = QtWidgets.QSpinBox(minimum=1, maximum=50, value=lay.passes)
        n = sum(1 for it in self.design_items() if color in it.layers)
        f.addRow(sw)
        f.addRow("Nombre:", nm)
        f.addRow(sh)
        f.addRow(en)
        f.addRow("Velocidad:", sp)
        f.addRow("Potencia:", pw)
        f.addRow("Pasadas:", ps)
        f.addRow(QtWidgets.QLabel(f"{n} objeto(s) usan esta capa." if n else
                                  "Ningún trazo usa esta capa todavía (los valores se guardan)."))
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        bb.button(QtWidgets.QDialogButtonBox.Cancel).setText("Cancelar")
        bb.accepted.connect(d.accept)
        bb.rejected.connect(d.reject)
        f.addRow(bb)
        if d.exec_():
            lay.enabled = en.isChecked()
            lay.show = sh.isChecked()
            lay.speed = self.sp_from_disp(sp.value())
            lay.power = pw.value()
            lay.passes = ps.value()
            lay.name = nm.text().strip()
            self.layer_store[color] = lay
            self.save_layer_profiles()
            self.apply_layer_visibility()
            for it in self.design_items():
                if lay.enabled:
                    it.hidden_colors.discard(color)
                else:
                    it.hidden_colors.add(color)
                it.update()
            self.rebuild_layer_table()
            self._update_color_buttons()
            self.on_items_changed()

    def _update_palette_marks(self):
        self._update_color_buttons()

    def _update_color_buttons(self):
        if not hasattr(self, "color_buttons"):
            return
        sel_border = "#ffffff" if getattr(self, "dark", False) else "#000000"
        used = set(l.color for l in getattr(self, "layers", []))
        selc = set()
        try:
            for it in self.selected_items():
                if isinstance(it, DesignItem):
                    selc.update(it.layers.keys())
        except Exception:
            pass
        for i, (c, b) in enumerate(self.color_buttons.items()):
            on = c == self.current_color or c in selc
            txt = "white" if QtGui.QColor(c).lightness() < 140 else "black"
            lay = self.layer_store.get(c)
            named = bool(lay and lay.name)
            # número siempre visible; subrayado = capa en uso en esta cama; '•' = tiene nombre
            b.setText(f"{i:02d}" + ("•" if named else ""))
            b.setStyleSheet(f"background:{c}; color:{txt}; font-size:9px; font-weight:bold; "
                            f"text-decoration:{'underline' if c in used else 'none'}; "
                            f"border:{3 if on else 1}px solid {sel_border if on else '#888'}; "
                            f"border-radius:3px;")
            tip = [f"<b>Capa {i:02d}</b>" + (f" — {lay.name}" if named else "") + f"  <tt>{c}</tt>"]
            if lay:
                tip.append(f"{self.sp_to_disp(lay.speed):g} {self.speed_unit} · {lay.power:g} % · "
                           f"{lay.passes} pasada(s)")
            tip.append("<i>Clic: asignar a la selección · Doble clic: parámetros · "
                       "Clic derecho: nombre y más</i>")
            b.setToolTip("<br>".join(tip))

    def pick_color(self, color):
        self.current_color = color
        self.canvas.color = color
        self._update_color_buttons()
        allsel = [i for i in self.selected_items() if isinstance(i, DesignItem)]
        self._warn_locked(allsel, "cambiar de capa")
        sel = self.editable(allsel)
        for it in sel:
            it.recolor(color)
            if not self.layer_for(color).enabled:
                it.hidden_colors.add(color)
        if sel:
            self.sync_layers()

    def _add_vector_item(self, name, polys_abs):
        allp = np.vstack(polys_abs)
        mn = allp.min(axis=0)
        item = DesignItem(name, {self.current_color: [p - mn for p in polys_abs]})
        item.on_change = self.on_items_changed
        self.scene.addItem(item)
        item.setPos(mn[0], mn[1])
        self.scene.clearSelection()
        item.setSelected(True)
        self.sync_layers()
        return item

    def create_shape(self, kind, polys):
        names = dict(line="Línea", polyline="Polilínea", rect="Rectángulo", ellipse="Elipse",
                     polygon="Polígono")
        self._add_vector_item(names.get(kind, kind), polys)

    def insert_text(self, x, y):
        d = TextDialog(self)
        if d.exec_():
            text = d.txt.toPlainText().strip("\n")
            if text.strip():
                polys = text_to_polys(text, d.font.currentFont().family(), d.height.value(),
                                      d.bold.isChecked(), d.italic.isChecked())
                if polys:
                    allp = np.vstack(polys)
                    # el clic marca la esquina inferior izquierda del texto
                    polys = [p - allp.min(axis=0) + [x, y] for p in polys]
                    self._add_vector_item(f"Texto: {text.splitlines()[0][:20]}", polys)
        self.set_tool("select")

    def check_updates(self):
        """Actualiza el programa con 'git pull' si se instaló clonando el repositorio.
        Todo el trabajo (git, pip) corre en segundo plano para que la ventana no se congele."""
        d = os.path.dirname(os.path.abspath(__file__))
        if not os.path.isdir(os.path.join(d, ".git")):
            QtWidgets.QMessageBox.information(
                self, APP_NAME, "Esta copia no se instaló desde git, así que no se puede "
                "actualizar automáticamente.\nInstálala con 'git clone' (ver README.md).")
            return
        if getattr(self, "_upd", None) is not None:
            return
        self._upd_dialog("Buscando actualizaciones…")
        self._upd = UpdateWorker(d, "check")
        self._upd.progress.connect(self._upd_progress)
        self._upd.done.connect(self._upd_checked)
        self._upd.start()

    def _upd_dialog(self, text):
        dlg = QtWidgets.QProgressDialog(text, None, 0, 0, self)
        dlg.setWindowTitle(APP_NAME)
        dlg.setWindowModality(Qt.WindowModal)
        dlg.setMinimumDuration(0)
        dlg.setCancelButton(None)
        dlg.setMinimumWidth(380)
        dlg.show()
        self._upd_dlg = dlg

    def _upd_progress(self, text):
        if getattr(self, "_upd_dlg", None) is not None:
            self._upd_dlg.setLabelText(text)
        self.statusBar().showMessage(text)

    def _upd_close(self):
        if getattr(self, "_upd_dlg", None) is not None:
            self._upd_dlg.close()
            self._upd_dlg = None
        if getattr(self, "_upd", None) is not None:
            self._upd.wait(2000)
            self._upd = None
        self.statusBar().clearMessage()

    def _upd_checked(self, ok, info):
        d = self._upd.repo
        self._upd_close()
        if not ok:
            QtWidgets.QMessageBox.warning(self, APP_NAME, f"No se pudo consultar el repositorio:\n{info}")
            return
        behind, log = info
        if behind == 0:
            QtWidgets.QMessageBox.information(self, APP_NAME, f"Ya tienes la última versión ({APP_VERSION}).")
            return
        r = QtWidgets.QMessageBox.question(
            self, APP_NAME, f"Hay {behind} cambio(s) nuevo(s):\n\n{log[:1500]}\n\n¿Actualizar ahora?")
        if r != QtWidgets.QMessageBox.Yes:
            return
        self._upd_dialog("Descargando la nueva versión…")
        self._upd = UpdateWorker(d, "install")
        self._upd.progress.connect(self._upd_progress)
        self._upd.done.connect(self._upd_installed)
        self._upd.start()

    def _upd_installed(self, ok, info):
        self._upd_close()
        if ok:
            QtWidgets.QMessageBox.information(
                self, APP_NAME, "Actualizado. Cierra el programa y vuelve a abrirlo para usar la nueva versión.")
        else:
            QtWidgets.QMessageBox.warning(self, APP_NAME, f"No se pudo actualizar:\n{info}")

    def open_calibration(self):
        if getattr(self, "_calib", None) is not None:
            self._calib.close()
            self._calib.deleteLater()
        self._calib = CalibrationDialog(self)   # se recrea para tomar la unidad de velocidad actual
        self._calib.show()
        self._calib.raise_()

    # ───────────────────────── cama / vista ─────────────────────────
    # ───────────────────────── camas de la hoja ─────────────────────────
    BED_GAP = 40.0      # separación entre camas en el lienzo (mm)
    BED_COLS = 5        # camas por fila en el lienzo

    @staticmethod
    def _new_bed_dict(name, machine):
        return dict(name=name, machine=machine, ox=0.0, oy=0.0, cut=False)

    @property
    def beds(self):
        return self.plates[self.plate_i]["beds"]

    @property
    def bed_i(self):
        p = self.plates[self.plate_i]
        p["bed_i"] = min(max(p.get("bed_i", 0), 0), len(p["beds"]) - 1)
        return p["bed_i"]

    @property
    def bed(self):
        return self.beds[self.bed_i]

    def _bed_machine(self, b):
        return self._machine_by_id(b.get("machine")) or self.cfg.machine()

    def bed_rect(self, b):
        m = self._bed_machine(b)
        return QtCore.QRectF(b["ox"], b["oy"], float(m["bed_w"]), float(m["bed_h"]))

    def bed_index_at(self, x, y, beds=None):
        beds = self.beds if beds is None else beds
        best, bd = 0, 1e18
        for i, b in enumerate(beds):
            r = self.bed_rect(b)
            if r.contains(QtCore.QPointF(x, y)):
                return i
            dx = max(r.left() - x, 0, x - r.right())
            dy = max(r.top() - y, 0, y - r.bottom())
            if dx * dx + dy * dy < bd:
                best, bd = i, dx * dx + dy * dy
        return best

    def bed_index_of_item(self, it, beds=None):
        c = it.scene_rect().center()
        return self.bed_index_at(c.x(), c.y(), beds)

    def items_of_bed(self, i, items=None, beds=None):
        items = self.all_items() if items is None else items
        return [it for it in items if self.bed_index_of_item(it, beds) == i]

    def layout_beds(self, owner=None):
        """Coloca las camas en una matriz de hasta BED_COLS columnas (la 6.ª va debajo de la 1.ª)
        y mueve con cada cama sus objetos."""
        if owner is None:
            owner = {id(it): self.bed_index_of_item(it) for it in self.all_items()}
        n, C, gap = len(self.beds), self.BED_COLS, self.BED_GAP
        sizes = [(float(self._bed_machine(b)["bed_w"]), float(self._bed_machine(b)["bed_h"])) for b in self.beds]
        col_w = [max((sizes[i][0] for i in range(c, n, C)), default=0) for c in range(C)]
        row_h = [max(sizes[i][1] for i in range(r * C, min(n, r * C + C))) for r in range((n + C - 1) // C)]
        moves = {}
        top = row_h[0] if row_h else 0.0      # la primera fila apoya en y = 0; las demás, debajo
        for i, b in enumerate(self.beds):
            r, c = divmod(i, C)
            if c == 0 and r > 0:
                top -= row_h[r - 1] + gap * 2      # más aire entre filas para la casilla «Cortada»
            x = sum(col_w[:c]) + gap * c
            y = top - sizes[i][1]                 # alineadas por arriba dentro de cada fila
            if (b["ox"], b["oy"]) != (x, y):
                moves[i] = (x - b["ox"], y - b["oy"])
                b["ox"], b["oy"] = x, y
        if moves:
            for it in self.all_items():
                d = moves.get(owner[id(it)])
                if d:
                    it.moveBy(*d)
        self.draw_bed()

    def set_active_bed(self, i):
        if not (0 <= i < len(self.beds)) or i == self.bed_i:
            return
        self.plates[self.plate_i]["bed_i"] = i
        self._activate_machine(self._bed_machine(self.bed)["id"])
        self.draw_bed()
        self._refresh_plate_labels()
        self.update_estimate()
        self.statusBar().showMessage(f"Cama activa: {self.bed['name']}", 2000)

    def add_bed(self):
        n = len(self.beds) + 1
        names = {b["name"] for b in self.beds}
        while f"Cama {n}" in names:
            n += 1
        self._step(self._add_bed, f"Cama {n}")

    def _add_bed(self, name):
        self.beds.append(self._new_bed_dict(name, self._bed_machine(self.bed)["id"]))
        self.plates[self.plate_i]["bed_i"] = len(self.beds) - 1
        self.layout_beds()
        self.fit_view()
        self._refresh_plate_labels()
        self._mark_dirty()

    def remove_bed(self, i):
        if len(self.beds) < 2:
            QtWidgets.QMessageBox.information(self, APP_NAME, "La hoja debe tener al menos una cama. "
                                              "Para quitarla, cierra la hoja.")
            return
        its = self.items_of_bed(i)
        if its:
            r = QtWidgets.QMessageBox.question(
                self, APP_NAME, f"«{self.beds[i]['name']}» tiene {len(its)} objeto(s). "
                "¿Eliminar la cama y su contenido?")
            if r != QtWidgets.QMessageBox.Yes:
                return

        def do():
            for it in its:
                self.scene.removeItem(it)
            self.beds.pop(i)
            self.plates[self.plate_i]["bed_i"] = max(0, min(self.bed_i, len(self.beds) - 1))
            self.layout_beds()
            self._activate_machine(self._bed_machine(self.bed)["id"])
            self.sync_layers()
            self._refresh_plate_labels()
            self._mark_dirty()
        self._step(do)

    def rename_bed(self, i):
        name, ok = QtWidgets.QInputDialog.getText(self, "Renombrar cama", "Nombre de la cama:",
                                                  text=self.beds[i]["name"])
        if ok and name.strip():
            self.beds[i]["name"] = name.strip()
            self.draw_bed()
            self._refresh_plate_labels()
            self._mark_dirty()

    def set_bed_cut(self, i, cut):
        if self.beds[i].get("cut") == bool(cut):
            return
        self.beds[i]["cut"] = bool(cut)
        self.draw_bed()
        self._refresh_plate_labels()
        self._mark_dirty()
        self._undo_timer.start()

    def bed_context_menu(self, x, y, gpos):
        i = self.bed_index_at(x, y)
        b = self.beds[i]
        m = QtWidgets.QMenu(self)
        m.addAction(f"Activar «{b['name']}»", lambda: self.set_active_bed(i)).setEnabled(i != self.bed_i)
        m.addAction("Marcar como pendiente" if b.get("cut") else "Marcar como cortada",
                    lambda: self.set_bed_cut(i, not b.get("cut")))
        m.addAction("Renombrar cama…", lambda: self.rename_bed(i))
        m.addSeparator()
        if getattr(self, "clipboard", None):
            m.addAction("Pegar aquí", lambda: self.paste((x, y)))
            m.addSeparator()
        m.addAction("＋ Agregar cama", self.add_bed)
        m.addAction("Eliminar esta cama", lambda: self.remove_bed(i)).setEnabled(len(self.beds) > 1)
        m.exec_(gpos)

    def draw_bed(self):
        """Dibuja todas las camas de la hoja: área, cuadrícula, título y casilla «Cortada»."""
        for it in self.bed_items:
            self.scene.removeItem(it)
        self.bed_items = []
        self._bed_marks = []
        th = self.theme()
        total = QtCore.QRectF()
        for i, b in enumerate(self.beds):
            r = self.bed_rect(b)
            total = total.united(r)
            ox, oy, W, H = r.x(), r.y(), r.width(), r.height()
            active = i == self.bed_i
            cut = b.get("cut", False)
            bed = self.scene.addRect(r, QtGui.QPen(Qt.NoPen), QtGui.QBrush(QtGui.QColor(th["bed"])))
            bed.setZValue(-20)
            self.bed_items.append(bed)
            for x in range(0, int(W) + 1, 10):
                pen = QtGui.QPen(QtGui.QColor(th["major"] if x % 50 == 0 else th["minor"]))
                pen.setCosmetic(True)
                ln = self.scene.addLine(ox + x, oy, ox + x, oy + H, pen)
                ln.setZValue(-19)
                self.bed_items.append(ln)
            for y in range(0, int(H) + 1, 10):
                pen = QtGui.QPen(QtGui.QColor(th["major"] if y % 50 == 0 else th["minor"]))
                pen.setCosmetic(True)
                ln = self.scene.addLine(ox, oy + y, ox + W, oy + y, pen)
                ln.setZValue(-19)
                self.bed_items.append(ln)
            if cut:      # cama cortada: velo verde
                veil = self.scene.addRect(r, QtGui.QPen(Qt.NoPen),
                                          QtGui.QBrush(QtGui.QColor(46, 160, 67, 45)))
                veil.setZValue(-17)
                self.bed_items.append(veil)
            col = "#2e7d32" if cut else ("#1e88e5" if active else th["border"])
            border = QtGui.QPen(QtGui.QColor(col))
            border.setCosmetic(True)
            border.setWidthF(3 if (active or cut) else 1)
            rr = self.scene.addRect(r, border)
            rr.setZValue(-18)
            self.bed_items.append(rr)
            # número de la cama, discreto, en la esquina inferior derecha (tamaño fijo en pantalla)
            m = self._bed_machine(b)
            num = str(i + 1)
            if not re.fullmatch(r"Cama \d+", b["name"]):
                num += f" · {b['name']}"
            t = QtWidgets.QGraphicsSimpleTextItem(num)
            f = t.font()
            f.setBold(True)
            f.setPointSizeF(f.pointSizeF() + 2)
            t.setFont(f)
            t.setToolTip(f"{b['name']} — {m['name']} ({m['bed_w']:g} × {m['bed_h']:g} mm)")
            tc = QtGui.QColor(col if (active or cut) else th["major"])
            tc.setAlpha(200)
            t.setBrush(tc)
            t.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations)
            t.setPos(ox + W, oy)
            br = t.boundingRect()
            t.setZValue(-16)
            self.scene.addItem(t)
            self.bed_items.append(t)
            # casilla «Cortada» sobre la esquina superior derecha
            cb = QtWidgets.QCheckBox("Cortada")
            cb.setChecked(cut)
            cb.setToolTip(f"Marca «{b['name']}» cuando ya la cortaste")
            cb.setStyleSheet(self._bed_check_css())
            cb.setAttribute(Qt.WA_TranslucentBackground)
            cb.toggled.connect(lambda v, k=i: QtCore.QTimer.singleShot(0, lambda: self.set_bed_cut(k, v)))
            px = self.scene.addWidget(cb)
            px.setFlag(QtWidgets.QGraphicsItem.ItemIgnoresTransformations)
            sz = cb.sizeHint()
            px.setPos(ox + W, oy + H)
            self._bed_marks.append((t, px, cb, W, i))
            px.setZValue(61)
            self.bed_items.append(px)
        self.scene.setSceneRect(total.adjusted(-80, -80, 80, 120))
        self._update_bed_checks()
        self.canvas.ruler_origin = (self.bed["ox"], self.bed["oy"])
        self.canvas.update_rulers()
        # marcador del cabezal
        if self.head_item is None:
            pen = QtGui.QPen(QtGui.QColor("#e53935"))
            pen.setCosmetic(True)
            pen.setWidth(2)
            path = QtGui.QPainterPath()
            path.moveTo(-6, 0); path.lineTo(6, 0)
            path.moveTo(0, -6); path.lineTo(0, 6)
            path.addEllipse(QtCore.QPointF(0, 0), 3, 3)
            self.head_item = self.scene.addPath(path, pen)
            self.head_item.setZValue(100)
            self.head_item.setVisible(False)

    def _update_bed_checks(self):
        """Adapta la casilla «Cortada» y el número de cada cama al zoom para que nunca tapen las camas:
        - zoom normal: «☐ Cortada» completa, sobre la esquina superior derecha;
        - cama pequeña en pantalla: solo el cuadrito, dentro de la esquina, a lo sumo 1/4 del ancho de la cama;
        - cama diminuta: se oculta (el velo verde sigue indicando el estado; clic derecho para cambiarlo)."""
        k = abs(self.canvas.transform().m11()) or 1.0
        gap_px = self.BED_GAP * 2 * k
        for t, px, cb, W, i in getattr(self, "_bed_marks", []):
            bed_px = W * k
            cb.setText("Cortada")
            full = cb.sizeHint()
            fits_above = i < self.BED_COLS or gap_px >= full.height() + 6
            if bed_px >= full.width() * 1.15 and fits_above:
                px.setVisible(True)
                px.resize(QtCore.QSizeF(full))
                px.setTransform(QtGui.QTransform.fromTranslate(-full.width(), -full.height() - 3))
            else:
                cb.setText("")
                ind = cb.sizeHint()
                px.resize(QtCore.QSizeF(ind))
                sc = min(1.0, bed_px * 0.25 / max(ind.width(), 1))
                px.setVisible(sc * ind.width() >= 9)
                px.setTransform(QtGui.QTransform.fromScale(sc, sc)
                                * QtGui.QTransform.fromTranslate(-ind.width() * sc - 3, 3))
            br = t.boundingRect()
            sn = min(1.0, bed_px * 0.3 / max(br.width(), 1))
            t.setVisible(sn * br.height() >= 6)
            t.setTransform(QtGui.QTransform.fromScale(sn, sn)
                           * QtGui.QTransform.fromTranslate(-br.width() * sn - 4, -br.height() * sn - 2))

    def _bed_check_css(self):
        """Casilla con cuadrito siempre visible (claro y oscuro) y visto verde al marcarla."""
        if not getattr(self, "_check_png", None):
            pm = QtGui.QPixmap(32, 32)
            pm.fill(Qt.transparent)
            p = QtGui.QPainter(pm)
            p.setRenderHint(QtGui.QPainter.Antialiasing)
            pen = QtGui.QPen(QtGui.QColor("white"), 5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
            p.setPen(pen)
            p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(7, 17), QtCore.QPointF(13, 23), QtCore.QPointF(25, 9)]))
            p.end()
            path = os.path.join(tempfile.gettempdir(), f"cutcam_check_{os.getpid()}.png")
            pm.save(path)
            self._check_png = path.replace("\\", "/")
        dark = getattr(self, "dark", False)
        fg, box, bg = ("#eeeeee", "#bbbbbb", "#2b2b2b") if dark else ("#222222", "#555555", "#ffffff")
        return (f"QCheckBox {{ background: transparent; font-weight: bold; color: {fg}; spacing: 5px; }}"
                f"QCheckBox::indicator {{ width: 15px; height: 15px; border: 2px solid {box};"
                f" border-radius: 3px; background: {bg}; }}"
                f"QCheckBox::indicator:hover {{ border-color: #1e88e5; }}"
                f"QCheckBox::indicator:checked {{ background: #2e7d32; border-color: #2e7d32;"
                f" image: url({self._check_png}); }}")

    def fit_view(self):
        r = QtCore.QRectF()
        for b in self.beds:
            r = r.united(self.bed_rect(b))
        self.canvas.fitInView(r.adjusted(-15, -15, 15, 30), Qt.KeepAspectRatio)
        self._update_bed_checks()

    def bed_job(self, i=None, items=None, beds=None, layers=None):
        """Trabajo de una cama, en coordenadas de esa cama (origen en su esquina inf. izq.)."""
        beds = self.beds if beds is None else beds
        i = self.bed_i if i is None else i
        b = beds[i]
        its = self.items_of_bed(i, items, beds)
        m = self._bed_machine(b)
        clip = (b["ox"], b["oy"], b["ox"] + float(m["bed_w"]), b["oy"] + float(m["bed_h"]))
        job = build_job(its, self.layers if layers is None else layers, start=(b["ox"], b["oy"]),
                        clip=clip, outside=self.outside_mode())
        return translate_job(job, -b["ox"], -b["oy"])

    def outside_mode(self):
        return "skip" if self.cfg.get("outside_mode", "clip", str) == "skip" else "clip"

    def outside_note(self, job):
        n = getattr(job, "outside", 0)
        if not n:
            return ""
        if job.outside_mode == "skip":
            return f"⚠ {n} trazo(s)/imagen(es) salen de la cama y se OMITEN por completo."
        return f"⚠ {n} trazo(s)/imagen(es) salen de la cama: solo se hará la parte de adentro."

    def _fill_machine_combo(self):
        self.cmb_machine.blockSignals(True)
        self.cmb_machine.clear()
        for m in self.cfg.machines():
            self.cmb_machine.addItem(f"{m['name']}  ({m['bed_w']:g}×{m['bed_h']:g})", m["id"])
        self.cmb_machine.setCurrentIndex(max(0, self.cmb_machine.findData(self.cfg.active_id)))
        self.cmb_machine.blockSignals(False)

    def switch_machine(self, idx):
        """Cambia la máquina de la cama activa."""
        mid = self.cmb_machine.itemData(idx)
        if not mid or mid == self.cfg.active_id:
            return
        self._activate_machine(mid)
        self.bed["machine"] = mid
        self.layout_beds()
        self.fit_view()
        self._refresh_plate_labels()
        self._mark_dirty()
        self.log(f"{self.bed['name']}: máquina {self.cfg.machine()['name']} "
                 f"({self.cfg.bed_w:g} × {self.cfg.bed_h:g} mm).")

    def _machine_by_id(self, mid):
        return next((m for m in self.cfg.machines() if m["id"] == mid), None)

    def _fix_bed_machines(self):
        """Camas cuya máquina ya no existe pasan a la máquina activa."""
        ids = {m["id"] for m in self.cfg.machines()}
        for p in self.plates:
            for b in p["beds"]:
                if b.get("machine") not in ids:
                    b["machine"] = self.cfg.active_id

    def _activate_machine(self, mid, fit=False):
        """Pone 'mid' como máquina activa: perfiles de capa, cama dibujada y selector."""
        if mid == self.cfg.active_id:
            return
        old = (self.cfg.bed_w, self.cfg.bed_h)
        self.save_layer_profiles()
        self.cfg.set_active(mid)
        self._load_machine_profiles()
        self.draw_bed()
        if fit or old != (self.cfg.bed_w, self.cfg.bed_h):
            self.fit_view()
        self._fill_machine_combo()
        self.update_estimate()
        self._update_color_buttons()

    def _profiles_of(self, mid):
        """Perfiles de capa {color: Layer} de una máquina cualquiera."""
        if mid == self.cfg.active_id:
            return self.layer_store
        out = {}
        for c, d in self.cfg.get_json(f"layer_profiles_{mid}", {}).items():
            try:
                out[c] = Layer(c, True, int(d["speed"]), float(d["power"]), int(d["passes"]),
                               True, str(d.get("name", "")))
            except (KeyError, TypeError, ValueError):
                pass
        return out

    def _load_machine_profiles(self):
        """Carga los parámetros de capa guardados para la máquina activa."""
        self.layer_store = {}
        for c, d in self.cfg.get_json(f"layer_profiles_{self.cfg.active_id}", {}).items():
            try:
                self.layer_store[c] = Layer(c, True, int(d["speed"]), float(d["power"]), int(d["passes"]),
                                            True, str(d.get("name", "")))
            except (KeyError, TypeError, ValueError):
                pass
        new = []
        for l in self.layers:
            nl = self.layer_store.setdefault(l.color, Layer(l.color))
            nl.enabled, nl.show = l.enabled, l.show
            new.append(nl)
        self.layers = new
        self.rebuild_layer_table()

    def after_machine_change(self):
        self.draw_bed()
        self.fit_view()
        self._fill_machine_combo()
        self.update_estimate()
        if hasattr(self, "plates"):
            self._refresh_plate_labels()

    def open_settings(self):
        old = self.cfg.active_id
        self.save_layer_profiles()
        d = MachinesDialog(self.cfg, self)
        if d.exec_():
            d.save()
            if self.cfg.active_id != old:
                self._load_machine_profiles()
            self._fix_bed_machines()
            self.bed["machine"] = self.cfg.active_id
            self.layout_beds()
            self.after_machine_change()

    # ───────────────────────── diseño ─────────────────────────
    def design_items(self):
        return [i for i in self.scene.items() if isinstance(i, DesignItem)]

    def image_items(self):
        return [i for i in self.scene.items() if isinstance(i, ImageItem)]

    def all_items(self):
        return [i for i in self.scene.items() if isinstance(i, (DesignItem, ImageItem))]

    def selected_items(self):
        try:
            return [i for i in self.scene.selectedItems() if isinstance(i, (DesignItem, ImageItem))]
        except RuntimeError:   # la escena ya se destruyó (cierre del programa)
            return []

    def open_dialog(self):
        files, _ = QtWidgets.QFileDialog.getOpenFileNames(
            self, "Abrir", "",
            "Todo lo compatible (*.cutcam *.laserpy *.svg *.dxf *.pdf *.ai *.png *.jpg *.jpeg *.bmp "
            "*.gif *.tif *.tiff *.webp);;Proyecto CutCAM (*.cutcam *.laserpy);;"
            "Vectores (*.svg *.dxf *.pdf *.ai);;Imágenes (*.png *.jpg *.jpeg *.bmp *.gif *.tif *.tiff *.webp)")
        if files:
            proj = [f for f in files if f.lower().endswith(PROJECT_EXTS)]
            if proj:
                self.open_project(proj[0])
            rest = [f for f in files if not f.lower().endswith(PROJECT_EXTS)]
            if rest:
                self.import_files(rest)

    # ───────────────────────── proyecto (.cutcam) ─────────────────────────
    def _update_title(self):
        name = os.path.basename(self.project_path) if self.project_path else "Sin título"
        self.setWindowTitle(f"{'• ' if self._dirty else ''}{name} — {APP_NAME} {APP_VERSION}")

    def _mark_dirty(self):
        self._dirty = True
        self._update_title()

    def _has_content(self):
        if self.all_items():
            return True
        return any(p["state"] and p["state"]["items"] for i, p in enumerate(self.plates)
                   if i != self.plate_i)

    def save_project(self, ask=False):
        path = self.project_path
        if path and path.lower().endswith(".laserpy"):
            ask = True                    # proyecto antiguo: proponer guardarlo como .cutcam
            path = os.path.splitext(path)[0] + PROJECT_EXT
        if ask or not path:
            sug = path or os.path.join(os.path.expanduser("~"),
                                       self._safe(self.plates[0]["name"]) + PROJECT_EXT)
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Guardar proyecto", sug,
                                                            f"Proyecto CutCAM (*{PROJECT_EXT})")
            if not path:
                return False
            if not path.lower().endswith(PROJECT_EXT):
                path = os.path.splitext(path)[0] + PROJECT_EXT if path.lower().endswith(".laserpy") \
                    else path + PROJECT_EXT
        self._save_current_plate()
        try:
            self._fix_bed_machines()
            mids = {b["machine"] for p in self.plates for b in p["beds"]}
            data = project_to_dict(self.plates, self.plate_i,
                                   {m: self._profiles_of(m) for m in mids},
                                   {m: self._machine_by_id(m) for m in mids})
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False)
            os.replace(tmp, path)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, APP_NAME, f"No se pudo guardar el proyecto:\n{e}")
            return False
        self.project_path = path
        self._dirty = False
        self._update_title()
        self.log(f"Proyecto guardado: {path}")
        self.statusBar().showMessage("Proyecto guardado", 2500)
        return True

    def maybe_save(self):
        """True si se puede continuar (guardado, descartado o sin cambios)."""
        if not self._dirty or not self._has_content():
            return True
        r = QtWidgets.QMessageBox.question(
            self, APP_NAME, "El proyecto tiene cambios sin guardar. ¿Guardarlos?",
            QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard | QtWidgets.QMessageBox.Cancel)
        if r == QtWidgets.QMessageBox.Save:
            return self.save_project()
        return r == QtWidgets.QMessageBox.Discard

    def open_project(self, path):
        if not self.maybe_save():
            return
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            plates, active, mparams = project_from_dict(data)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, APP_NAME, f"No se pudo abrir el proyecto:\n{e}")
            return
        # máquina de cada cama
        ids = {m["id"] for m in self.cfg.machines()}
        missing = set()
        remap = {}
        for p in plates:
            for b in p["beds"]:
                pm = b.get("machine") or {}
                mid = pm.get("id")
                b["_size"] = (float(pm.get("bed_w", 0) or 0), float(pm.get("bed_h", 0) or 0))
                if mid not in ids:
                    missing.add(pm.get("name", "?"))
                    remap[mid] = self.cfg.active_id
                    b["machine"] = self.cfg.active_id
                else:
                    b["machine"] = mid
        for name in missing:
            self.log(f"⚠ La máquina «{name}» del proyecto no existe aquí; esas camas usan "
                     f"{self.cfg.machine()['name']}.")
        # parámetros de capa guardados frente a los actuales de cada máquina
        self.save_layer_profiles()
        diffs = []
        for mid, params in mparams.items():
            local_mid = remap.get(mid, mid)
            if local_mid not in ids:
                continue
            cur = self._profiles_of(local_mid)
            for c, p in params.items():
                if c in cur and (cur[c].speed, cur[c].power, cur[c].passes) != (p["speed"], p["power"], p["passes"]):
                    diffs.append(f"{self._machine_by_id(local_mid)['name']}: {self.layer_label(c)}")
        use_project = True
        if diffs:
            r = QtWidgets.QMessageBox.question(
                self, "Parámetros de capas",
                "Algunas capas tienen parámetros distintos a los actuales:\n  " + "\n  ".join(diffs[:12]) +
                "\n\nSí: usar los guardados en el proyecto (repetir el corte tal cual).\n"
                "No: usar los parámetros actuales de cada máquina.")
            use_project = r == QtWidgets.QMessageBox.Yes
        for mid, params in mparams.items():
            local_mid = remap.get(mid, mid)
            if local_mid not in ids:
                continue
            store = self._profiles_of(local_mid)
            for c, p in params.items():
                if use_project or c not in store:
                    lay = store.setdefault(c, Layer(c))
                    lay.speed, lay.power, lay.passes = p["speed"], p["power"], p["passes"]
                    if p.get("name"):
                        lay.name = p["name"]
            self.cfg.set_json(f"layer_profiles_{local_mid}", {
                c: dict(speed=l.speed, power=l.power, passes=l.passes, name=l.name) for c, l in store.items()})
        # hojas y camas
        self.plates = [dict(name=p["name"], state=p["state"], undo=None, undo_i=-1, beds=p["beds"],
                            bed_i=min(max(p["bed_i"], 0), len(p["beds"]) - 1)) for p in plates]
        self.plate_i = active
        self._activate_machine(self._bed_machine(self.bed)["id"], fit=True)
        self.plate_tabs.blockSignals(True)
        while self.plate_tabs.count():
            self.plate_tabs.removeTab(0)
        for p in self.plates:
            self.plate_tabs.addTab(p["name"])
        self.plate_i = active
        self.plate_tabs.setCurrentIndex(active)
        self.plate_tabs.blockSignals(False)
        self._restore(self.plates[active]["state"], shared_params=True)
        # a qué cama pertenece cada objeto, según el tamaño con que se guardó cada cama
        owner = {}
        for it in self.all_items():
            c = it.scene_rect().center()
            best, bd = 0, 1e18
            for k, b in enumerate(self.beds):
                w, h = b.get("_size") or (0, 0)
                r = QtCore.QRectF(b["ox"], b["oy"], w, h) if w and h else self.bed_rect(b)
                dx = max(r.left() - c.x(), 0, c.x() - r.right())
                dy = max(r.top() - c.y(), 0, c.y() - r.bottom())
                if dx * dx + dy * dy < bd:
                    best, bd = k, dx * dx + dy * dy
            owner[id(it)] = best
        for p in self.plates:
            for b in p["beds"]:
                b.pop("_size", None)
        self.layout_beds(owner)
        self.sync_layers()
        self._undo, self._undo_i = [], -1
        self.push_undo()
        self._refresh_plate_labels()
        self.project_path = path
        self._dirty = False
        self._update_title()
        self.fit_view()
        n = sum(len(p["state"]["items"]) for p in self.plates)
        self.log(f"Proyecto abierto: {path} ({len(self.plates)} hoja(s), "
                 f"{sum(len(p['beds']) for p in self.plates)} cama(s), {n} objeto(s)).")

    def import_files(self, files):
        for path in files:
            if path.lower().endswith(PROJECT_EXTS):
                self.open_project(path)
                continue
            if path.lower().endswith(IMAGE_EXTS):
                self.import_image(path)
                continue
            page = 0
            if path.lower().endswith((".pdf", ".ai")):
                try:
                    n = pdf_page_count(path)
                except Exception:
                    n = 1
                if n > 1:
                    page, ok = QtWidgets.QInputDialog.getInt(
                        self, "PDF con varias páginas",
                        f"{os.path.basename(path)} tiene {n} páginas.\n¿Cuál importar?", 1, 1, n)
                    if not ok:
                        continue
                    page -= 1
            try:
                shapes = load_file(path, page)
            except Exception as e:
                QtWidgets.QMessageBox.warning(self, "No se pudo importar",
                                              f"{os.path.basename(path)}:\n{e}")
                continue
            name = os.path.basename(path)
            # colocar en la esquina inferior izquierda con un pequeño margen
            o = (self.bed["ox"] + 10.0, self.bed["oy"] + 10.0)      # en la cama activa
            placed = [(c, [p + o for p in polys]) for c, polys in shapes]
            self.scene.clearSelection()
            if len(placed) > self.MAX_SEPARATE:
                items = [self.add_shapes_item(name, placed)]
                self.log(f"ℹ {name} tiene {len(placed)} objetos: se importó agrupado "
                         "(usa Desagrupar si necesitas separarlos).")
            else:
                items = [self.add_shapes_item(name, [sh]) for sh in placed]
            for it in items:
                it.setSelected(True)
            n = sum(len(p) for _, p in shapes)
            r = self.selection_rect(items)
            cols = len({c for c, _ in shapes})
            self.log(f"Importado {name}: {len(shapes)} objetos, {n} trazos, {cols} colores, "
                     f"{r.width():.1f} × {r.height():.1f} mm")
        self.sync_layers()

    def import_image(self, path, settings=None):
        try:
            gray, w_mm = load_image(path)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "No se pudo abrir la imagen",
                                          f"{os.path.basename(path)}:\n{e}")
            return
        if settings is None:
            settings = ImageSettings()
            for k, v in self.cfg.get_json("image_defaults", {}).items():
                if hasattr(settings, k) and k != "enabled":
                    setattr(settings, k, type(getattr(settings, k))(v))
        item = ImageItem(os.path.basename(path), gray, w_mm, settings)
        item.on_change = self.on_items_changed
        self.scene.addItem(item)
        item.setPos(self.bed["ox"] + 10, self.bed["oy"] + 10)
        self.scene.clearSelection()
        item.setSelected(True)
        r = item.scene_rect()
        self.log(f"Imagen {item.name}: {gray.width}×{gray.height} px → "
                 f"{r.width():.1f} × {r.height():.1f} mm")
        self.on_items_changed()

    def sync_layers(self):
        used = []
        for it in self.design_items():
            for c in it.layers:
                if c not in used:
                    used.append(c)
        store = self.layer_store
        for l in self.layers:
            store[l.color] = l
        new = [l for l in self.layers if l.color in used]
        for c in used:
            if c not in [l.color for l in new]:
                new.append(store.setdefault(c, Layer(c)))
        self.layers = new
        self.rebuild_layer_table()
        self.apply_layer_visibility()
        self._update_color_buttons()
        self.on_items_changed()

    def rebuild_layer_table(self):
        for r in range(self.tbl.rowCount()):
            for c in range(self.tbl.columnCount()):
                wdg = self.tbl.cellWidget(r, c)
                if wdg is not None:
                    wdg.hide()
        self.tbl.setRowCount(0)
        self.tbl.setRowCount(len(self.layers))
        for r, lay in enumerate(self.layers):
            sw = QtWidgets.QTableWidgetItem(self.layer_label(lay.color, with_hex=True))
            sw.setToolTip(f"{self.layer_label(lay.color, True)}\n"
                          "Arrastra para reordenar · doble clic: parámetros y nombre")
            sw.setBackground(QtGui.QColor(lay.color))
            sw.setForeground(QtGui.QColor("white" if QtGui.QColor(lay.color).lightness() < 128 else "black"))
            sw.setFlags(Qt.ItemIsEnabled | Qt.ItemIsSelectable)
            self.tbl.setItem(r, 0, sw)
            for col, attr, tip in ((1, "show", "Mostrar u ocultar estos trazos en el lienzo"),
                                   (2, "enabled", "Salida: enviar esta capa al láser")):
                cb = QtWidgets.QCheckBox()
                cb.setChecked(getattr(lay, attr))
                cb.setToolTip(tip)
                cb.toggled.connect(lambda v, l=lay, a=attr: self._set_layer(l, a, v))
                cell = QtWidgets.QWidget()
                hl = QtWidgets.QHBoxLayout(cell)
                hl.setContentsMargins(0, 0, 0, 0)
                hl.setAlignment(Qt.AlignCenter)
                hl.addWidget(cb)
                self.tbl.setCellWidget(r, col, cell)
            sp = self.make_speed_spin(lay.speed)
            sp.setMinimumWidth(0)
            sp.valueChanged.connect(lambda v, l=lay: self._set_layer(l, "speed", self.sp_from_disp(v)))
            self.tbl.setCellWidget(r, 3, sp)
            sp = QtWidgets.QDoubleSpinBox(minimum=0, maximum=100, decimals=1, value=lay.power)
            sp.valueChanged.connect(lambda v, l=lay: self._set_layer(l, "power", v))
            self.tbl.setCellWidget(r, 4, sp)
            sp = QtWidgets.QSpinBox(minimum=1, maximum=50, value=lay.passes)
            sp.valueChanged.connect(lambda v, l=lay: self._set_layer(l, "passes", v))
            self.tbl.setCellWidget(r, 5, sp)

    def save_layer_profiles(self):
        """Guarda velocidad, potencia y pasadas de cada color para las próximas sesiones."""
        for l in self.layers:
            self.layer_store[l.color] = l
        self.cfg.set_json(f"layer_profiles_{self.cfg.active_id}", {
            c: dict(speed=l.speed, power=l.power, passes=l.passes, name=l.name)
            for c, l in self.layer_store.items()})

    def apply_layer_visibility(self):
        DesignItem.invisible = {l.color for l in self.layers if not l.show}
        for it in self.design_items():
            it.refresh_visibility()

    def _set_layer(self, layer, attr, value):
        setattr(layer, attr, value)
        if attr == "show":
            self.apply_layer_visibility()
            self._undo_timer.start()
            return
        if attr != "enabled":
            self.save_layer_profiles()
            self._update_color_buttons()
        if attr == "enabled":
            for it in self.design_items():
                if value:
                    it.hidden_colors.discard(layer.color)
                else:
                    it.hidden_colors.add(layer.color)
                it.update()
        self.on_items_changed()

    def move_layer_to(self, src, dst):
        if not (0 <= src < len(self.layers)) or src == dst:
            return
        lay = self.layers.pop(src)
        dst = max(0, min(dst, len(self.layers)))
        self.layers.insert(dst, lay)
        self.rebuild_layer_table()
        self.tbl.selectRow(dst)
        self.on_items_changed()

    def move_layer(self, d):
        r = self.tbl.currentRow()
        if r < 0 or not (0 <= r + d < len(self.layers)):
            return
        self.layers[r], self.layers[r + d] = self.layers[r + d], self.layers[r]
        self.rebuild_layer_table()
        self.tbl.selectRow(r + d)
        self.on_items_changed()

    def editable(self, items=None):
        """Objetos seleccionados que se pueden modificar (no bloqueados)."""
        items = self.selected_items() if items is None else items
        return [i for i in items if not getattr(i, "locked", False)]

    def _warn_locked(self, items, accion):
        n = sum(1 for i in items if getattr(i, "locked", False))
        if n:
            self.statusBar().showMessage(f"🔒 {n} objeto(s) bloqueado(s): no se pueden {accion}.", 3500)

    def delete_selected(self):
        sel = self.selected_items()
        self._warn_locked(sel, "borrar")
        for it in self.editable(sel):
            self.scene.removeItem(it)
        self.sync_layers()

    def duplicate_selected(self):
        sel = self.selected_items()
        if not sel:
            return
        dx = self.selection_rect(sel).width() + 5
        self.scene.clearSelection()
        for it in sel:
            if isinstance(it, ImageItem):
                import copy
                new = ImageItem(it.name, it.src, it.rect.width(), copy.copy(it.settings))
                self.scene.addItem(new)
                new.setTransform(it.transform())
            else:
                new = DesignItem(it.name, it.shapes)
                new.hidden_colors = set(it.hidden_colors)
                self.scene.addItem(new)
                new.setTransform(it.transform())
            new.setPos(it.pos() + QtCore.QPointF(dx, 0))
            new.on_change = self.on_items_changed
            new.setSelected(True)
        self.on_items_changed()

    def pattern_selected(self):
        """Patrón: repite la selección en cuadrícula o en círculo."""
        sel = self.selected_items()
        if not sel:
            QtWidgets.QMessageBox.information(self, APP_NAME, "Selecciona primero el objeto que quieres repetir.")
            return
        r = self.selection_rect(sel)
        bed = self.bed_rect(self.beds[self.bed_index_at(r.center().x(), r.center().y())])
        try:
            st = json.loads(self.cfg.get("pattern", "{}", str) or "{}")
        except Exception:
            st = {}
        dlg = PatternDialog(self, r, bed, st)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return
        self.cfg.set("pattern", json.dumps(dlg.settings()))
        pl = dlg.placements()
        if not pl:
            return
        recs = [self._record(it) for it in sel]

        def do():
            self.scene.clearSelection()
            for dx, dy, ang in pl:
                news = [self._make_item(tuple(t[:8]) + (False,), (dx, dy)) for t in recs]
                if ang:
                    c = np.array([r.center().x() + dx, r.center().y() + dy])
                    t = math.radians(ang)
                    R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
                    for it in news:
                        if isinstance(it, ImageItem):
                            it.rotate_about(ang, c)
                        else:
                            it.apply_affine(R, c)
                for it in news:
                    it.setSelected(True)
            for it in sel:
                it.setSelected(True)
            self.sync_layers()
            self.on_items_changed()
        self._step(do)
        self.statusBar().showMessage(f"Patrón: {len(pl)} copia(s) creada(s)", 3000)

    def center_selected(self):
        sel = self.editable()
        if sel:
            c = self.selection_rect(sel).center()
            bc = self.bed_rect(self.beds[self.bed_index_at(c.x(), c.y())]).center()
            for it in sel:
                it.moveBy(bc.x() - c.x(), bc.y() - c.y())

    def _step(self, fn, *a):
        """Ejecuta una acción como un paso propio del historial de deshacer."""
        self._undo_timer.stop()
        self.push_undo()           # cierra lo pendiente antes de la acción
        fn(*a)
        self._undo_timer.stop()
        self.push_undo()

    def rotate_selection(self, angle):
        self._step(self._rotate_selection, angle)

    def mirror_selection(self, horizontal):
        self._step(self._mirror_selection, horizontal)

    def align_selection(self, mode):
        self._step(self._align_selection, mode)

    def distribute_selection(self, horizontal):
        self._step(self._distribute_selection, horizontal)

    def _rotate_selection(self, angle):
        """Gira la selección 'angle' grados (positivo = antihorario) alrededor de su centro."""
        self._warn_locked(self.selected_items(), "rotar")
        sel = self.editable()
        if not sel or abs(angle % 360) < 1e-9:
            return
        r = self.selection_rect(sel)
        c = np.array([r.center().x(), r.center().y()])
        t = math.radians(angle)
        R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
        for it in sel:
            if isinstance(it, ImageItem):
                it.rotate_about(angle, c)
            else:
                it.apply_affine(R, c)
        self.on_items_changed()
        self.statusBar().showMessage(f"Rotado {angle:g}°", 2000)

    def _mirror_selection(self, horizontal):
        self._warn_locked(self.selected_items(), "reflejar")
        sel = self.editable()
        if not sel:
            return
        r = self.selection_rect(sel)
        c = np.array([r.center().x(), r.center().y()])
        M = np.array([[-1.0, 0.0], [0.0, 1.0]]) if horizontal else np.array([[1.0, 0.0], [0.0, -1.0]])
        for it in sel:
            if isinstance(it, ImageItem):
                it.mirror(horizontal, c)
            else:
                it.apply_affine(M, c)
        self.on_items_changed()
        self.statusBar().showMessage("Simetría " + ("horizontal" if horizontal else "vertical"), 2000)

    def _align_selection(self, mode):
        """mode: left, hcenter, right, bottom, vcenter, top. Con un objeto (o 'Cama') se alinea
        a la cama; con varios, a los límites de la selección (los bloqueados no se mueven)."""
        allsel = self.selected_items()
        self._warn_locked(allsel, "mover")
        sel = self.editable(allsel)
        if not sel:
            return
        to_bed = self.cmb_align.currentIndex() == 1 or len(allsel) == 1
        T = self.bed_rect(self.beds[self.bed_index_of_item(allsel[0])]) if to_bed else self.selection_rect(allsel)
        for it in sel:
            r = it.scene_rect()
            dx = dy = 0.0
            if mode == "left":
                dx = T.left() - r.left()
            elif mode == "hcenter":
                dx = T.center().x() - r.center().x()
            elif mode == "right":
                dx = T.right() - r.right()
            elif mode == "bottom":
                dy = T.top() - r.top()            # top() = Y mínima (abajo)
            elif mode == "vcenter":
                dy = T.center().y() - r.center().y()
            elif mode == "top":
                dy = T.bottom() - r.bottom()
            it.moveBy(dx, dy)
        self.on_items_changed()

    def _distribute_selection(self, horizontal):
        """Reparte los objetos con la misma separación entre ellos (mínimo 3)."""
        self._warn_locked(self.selected_items(), "mover")
        sel = self.editable()
        if len(sel) < 3:
            self.statusBar().showMessage("Selecciona al menos 3 objetos para distribuir.", 3000)
            return
        key = (lambda it: it.scene_rect().left()) if horizontal else (lambda it: it.scene_rect().top())
        sel = sorted(sel, key=key)
        rs = [it.scene_rect() for it in sel]
        if horizontal:
            total = rs[-1].right() - rs[0].left()
            gap = (total - sum(r.width() for r in rs)) / (len(rs) - 1)
            x = rs[0].left()
            for it, r in zip(sel, rs):
                it.moveBy(x - r.left(), 0)
                x += r.width() + gap
        else:
            total = rs[-1].bottom() - rs[0].top()
            gap = (total - sum(r.height() for r in rs)) / (len(rs) - 1)
            y = rs[0].top()
            for it, r in zip(sel, rs):
                it.moveBy(0, y - r.top())
                y += r.height() + gap
        self.on_items_changed()

    def _build_transform_palette(self):
        tb = QtWidgets.QToolBar("Alinear y transformar", self)
        tb.setObjectName("align_transform")
        tb.setIconSize(QtCore.QSize(22, 22))

        def btn(kind, tip, slot, sc=None):
            a = QtWidgets.QAction(make_tool_icon(kind), tip, self)
            a.setToolTip(tip + (f"   [{sc}]" if sc else ""))
            if sc:
                a.setShortcut(sc)
            a.triggered.connect(slot)
            tb.addAction(a)
            return a
        tb.addWidget(QtWidgets.QLabel(" Alinear a: "))
        self.cmb_align = QtWidgets.QComboBox()
        self.cmb_align.addItems(["Selección", "Cama"])
        self.cmb_align.setToolTip("Con un solo objeto siempre se alinea a la cama")
        tb.addWidget(self.cmb_align)
        for kind, tip in (("align_left", "Alinear a la izquierda"), ("align_hcenter", "Centrar horizontalmente"),
                          ("align_right", "Alinear a la derecha"), ("align_top", "Alinear arriba"),
                          ("align_vcenter", "Centrar verticalmente"), ("align_bottom", "Alinear abajo")):
            btn(kind, tip, lambda _, m=kind[6:]: self.align_selection(m))
        tb.addSeparator()
        btn("dist_h", "Distribuir horizontalmente (misma separación)", lambda: self.distribute_selection(True))
        btn("dist_v", "Distribuir verticalmente (misma separación)", lambda: self.distribute_selection(False))
        tb.addSeparator()
        tb.addWidget(QtWidgets.QLabel(" Rotar: "))
        self.sp_angle = QtWidgets.QDoubleSpinBox(minimum=0, maximum=360, decimals=1, suffix=" °")
        self.sp_angle.setValue(self.cfg.get("rot_angle", 90.0, float))
        self.sp_angle.setToolTip("Ángulo que giran los botones de rotar.\n"
                                 "Escribe un ángulo y pulsa Enter para girar la selección (antihorario).")
        self.sp_angle.lineEdit().returnPressed.connect(self._rotate_from_spin)
        self.sp_angle.valueChanged.connect(lambda v: (self.cfg.set("rot_angle", v), self._sync_rot_labels()))
        tb.addWidget(self.sp_angle)
        self.act_rot_ccw = btn("rot_ccw", "Rotar antihorario", lambda: self.rotate_selection(self.rot_angle()), "Ctrl+R")
        self.act_rot_cw = btn("rot_cw", "Rotar horario", lambda: self.rotate_selection(-self.rot_angle()), "Ctrl+Shift+R")
        btn("rot_180", "Rotar 180°", lambda: self.rotate_selection(180))
        self._sync_rot_labels()
        tb.addSeparator()
        btn("flip_h", "Simetría horizontal (espejo izquierda ↔ derecha)", lambda: self.mirror_selection(True), "Ctrl+H")
        btn("flip_v", "Simetría vertical (espejo arriba ↕ abajo)", lambda: self.mirror_selection(False), "Ctrl+J")
        tb.addSeparator()
        btn("pattern_grid", "Patrón: repetir la selección en cuadrícula o en círculo", self.pattern_selected)
        self.addToolBarBreak(Qt.TopToolBarArea)
        self.addToolBar(Qt.TopToolBarArea, tb)

    def _rotate_from_spin(self):
        # el QDoubleSpinBox emite returnPressed dos veces por cada Enter: se gira una sola vez
        now = time.monotonic()
        if now - getattr(self, "_last_spin_rot", 0) < 0.25:
            return
        self._last_spin_rot = now
        self.sp_angle.interpretText()
        self.rotate_selection(self.rot_angle())

    def rot_angle(self):
        sp = getattr(self, "sp_angle", None)
        return sp.value() if sp is not None else 90.0

    def _sync_rot_labels(self):
        """Los botones de rotar muestran el ángulo que van a girar."""
        a = self.rot_angle()
        if getattr(self, "b_rot", None) is not None:
            self.b_rot.setText(f"Rotar {a:g}°")
            self.b_rot.setToolTip(f"Gira la selección {a:g}° en sentido antihorario "
                                  "(el ángulo se cambia en la barra «Rotar»)")
        for name, txt in (("act_rot_ccw", "antihorario"), ("act_rot_cw", "horario")):
            act = getattr(self, name, None)
            if act is not None:
                act.setToolTip(f"Rotar {a:g}° {txt}" + ("   [Ctrl+R]" if txt == "antihorario" else "   [Ctrl+Shift+R]"))

    def rotate_selected(self):
        """Gira 90° antihorario la selección completa alrededor de su centro."""
        sel = self.selected_items()
        if not sel:
            return
        r0 = self.selection_rect(sel)
        c = r0.center()
        for it in sel:
            p = it.scene_rect().center()
            it.rotate90()
            q = it.scene_rect().center()
            tx, ty = c.x() - (p.y() - c.y()), c.y() + (p.x() - c.x())
            it.moveBy(tx - q.x(), ty - q.y())
        # conservar la esquina inferior izquierda de la selección
        r1 = self.selection_rect(sel)
        for it in sel:
            it.moveBy(r0.left() - r1.left(), r0.top() - r1.top())
        self.on_items_changed()

    # ───────────────────────── selección y grupos ─────────────────────────
    MAX_SEPARATE = 4000     # más objetos que esto se importan agrupados

    def selection_rect(self, items=None):
        items = self.selected_items() if items is None else items
        r = QtCore.QRectF()
        for it in items:
            r = r.united(it.scene_rect()) if not r.isNull() else it.scene_rect()
        return r

    def add_shapes_item(self, name, shapes_scene, select=False):
        """Crea un objeto a partir de formas en coordenadas de cama."""
        pts = [p for _, polys in shapes_scene for p in polys]
        mn = np.vstack(pts).min(axis=0)
        item = DesignItem(name, [(c, [p - mn for p in polys]) for c, polys in shapes_scene])
        self.scene.addItem(item)
        item.setPos(mn[0], mn[1])
        item.on_change = self.on_items_changed
        if select:
            item.setSelected(True)
        return item

    def _record(self, it):
        import copy
        t = it.transform()
        pos = (it.pos().x(), it.pos().y())
        if isinstance(it, ImageItem):
            return ("i", it.name, it.src, it.rect.width(), copy.copy(it.settings), pos,
                    (t.m11(), t.m22()), it.zValue(), it.locked)
        return ("v", it.name, list(it.shapes), None, set(it.hidden_colors), pos,
                (t.m11(), t.m22()), it.zValue(), it.locked)

    def copy_selected(self):
        sel = self.selected_items()
        if not sel:
            return
        self.clipboard = [self._record(it) for it in sel]
        r = self.selection_rect(sel)
        self.clip_origin = (r.left(), r.top())
        self._paste_n = 0
        self.statusBar().showMessage(f"{len(sel)} objeto(s) copiado(s)", 2000)

    def cut_selected(self):
        sel = self.selected_items()
        if not sel:
            return
        self.copy_selected()
        self._step(self.delete_selected)

    def paste(self, at=None):
        """Pega lo copiado. 'at' = punto de la cama donde va la esquina inferior izquierda;
        sin él, se pega desplazado 5 mm cada vez."""
        if not getattr(self, "clipboard", None):
            return

        def do():
            if at is not None:
                off = (at[0] - self.clip_origin[0], at[1] - self.clip_origin[1])
            else:
                self._paste_n += 1
                off = (5.0 * self._paste_n, -5.0 * self._paste_n)
            self.scene.clearSelection()
            for t in self.clipboard:
                it = self._make_item(tuple(t[:8]) + (False,), off)     # las copias salen desbloqueadas
                it.setSelected(True)
            self.sync_layers()
        self._step(do)
        self.statusBar().showMessage(f"{len(self.clipboard)} objeto(s) pegado(s)", 2000)

    def lock_selected(self, locked):
        sel = self.selected_items()
        if not sel:
            return

        def do():
            for it in sel:
                set_item_locked(it, locked)
            self.on_items_changed()
        self._step(do)
        self.canvas.viewport().update()
        self.statusBar().showMessage(("🔒 Bloqueado(s) " if locked else "🔓 Desbloqueado(s) ")
                                     + f"{len(sel)} objeto(s)", 2000)

    def context_menu(self, x, y, gpos):
        sel = self.selected_items()
        has = bool(sel)
        n_locked = sum(1 for i in sel if i.locked)
        n_edit = len(sel) - n_locked
        n_vec = sum(1 for i in sel if isinstance(i, DesignItem) and not i.locked)
        n_ung = sum(1 for i in sel if isinstance(i, DesignItem) and not i.locked and
                    (len(i.shapes) > 1 or i.n_polys() > 1))
        m = QtWidgets.QMenu(self)

        def add(text, slot, enabled=True, sc=None):
            a = m.addAction(text, slot)
            if sc:
                a.setShortcut(QtGui.QKeySequence(sc))
            a.setEnabled(enabled)
            return a
        add("Cortar", self.cut_selected, n_edit > 0, "Ctrl+X")
        add("Copiar", self.copy_selected, has, "Ctrl+C")
        add("Pegar aquí", lambda: self.paste((x, y)), bool(getattr(self, "clipboard", None)), "Ctrl+V")
        m.addSeparator()
        add("Duplicar", lambda: self._step(self.duplicate_selected), has, "Ctrl+D")
        add("Patrón (repetir)…", self.pattern_selected, has, "Ctrl+Shift+D")
        add("Eliminar", lambda: self._step(self.delete_selected), n_edit > 0, "Supr")
        m.addSeparator()
        add("Agrupar", lambda: self._step(self.group_selected), n_vec > 1, "Ctrl+G")
        add("Desagrupar", lambda: self._step(self.ungroup_selected), n_ung > 0, "Ctrl+Shift+G")
        m.addSeparator()
        add("🔒 Bloquear", lambda: self.lock_selected(True), n_edit > 0, "Ctrl+L")
        add("🔓 Desbloquear", lambda: self.lock_selected(False), n_locked > 0, "Ctrl+Shift+L")
        m.exec_(gpos)

    def select_all(self):
        for it in self.all_items():
            it.setSelected(True)

    def group_selected(self):
        sel = [i for i in self.editable() if isinstance(i, DesignItem)]
        if len(sel) < 2:
            return
        shapes = [sh for it in sel for sh in it.scene_shapes()]
        name = sel[0].name if len({i.name for i in sel}) == 1 else "Grupo"
        for it in sel:
            self.scene.removeItem(it)
        self.add_shapes_item(name, shapes, select=True)
        self.log(f"Agrupados {len(sel)} objetos.")
        self.sync_layers()

    def ungroup_selected(self):
        sel = [i for i in self.editable() if isinstance(i, DesignItem)]
        n = 0
        for it in sel:
            shapes = it.scene_shapes()
            if len(shapes) == 1:
                c, polys = shapes[0]
                if len(polys) < 2:
                    continue
                shapes = [(c, [p]) for p in polys]     # un nivel más: cada trazo suelto
            self.scene.removeItem(it)
            for sh in shapes:
                self.add_shapes_item(it.name, [sh], select=True)
                n += 1
        if n:
            self.log(f"Desagrupado en {n} objetos.")
            self.sync_layers()

    def select_layer(self, color):
        self.scene.clearSelection()
        for it in self.design_items():
            if color in it.layers:
                it.setSelected(True)

    # ───────────────────────── herramienta Cortar ─────────────────────────
    def _cut_targets(self):
        return [i for i in self.design_items() if not i.locked and i.isVisible()]

    def replace_item_polys(self, it, cuts):
        """cuts: {(índice_forma, índice_trazo): [tramos en coord. de cama]}.
        Sustituye el objeto por: el resto del objeto + un objeto por cada tramo."""
        shapes = it.scene_shapes()
        rest, new_pieces = [], []
        for si, (c, polys) in enumerate(shapes):
            keep = []
            for pi, p in enumerate(polys):
                if (si, pi) in cuts:
                    new_pieces += [(c, [q]) for q in cuts[(si, pi)]]
                else:
                    keep.append(p)
            if keep:
                rest.append((c, keep))
        self.scene.removeItem(it)
        out = []
        if rest:
            out.append(self.add_shapes_item(it.name, rest))
        for sh in new_pieces:
            out.append(self.add_shapes_item(it.name, [sh]))
        return out

    def cut_at_point(self, x, y, tol):
        """Tijeras: corta el trazo más cercano al punto. Un trazo cerrado necesita dos cortes."""
        pt = np.array([x, y])
        best = None
        for it in self._cut_targets():
            r = it.scene_rect().adjusted(-tol, -tol, tol, tol)
            if not r.contains(QtCore.QPointF(x, y)):
                continue
            for si, (c, polys) in enumerate(it.scene_shapes()):
                for pi, p in enumerate(polys):
                    d, sp = nearest_on_poly(p, pt)
                    if d <= tol and (best is None or d < best[0]):
                        best = (d, it, si, pi, sp, p)
        if best is None:
            self.statusBar().showMessage("Cortar: haz clic justo sobre un trazo.", 3000)
            return
        _, it, si, pi, sp, p = best
        if _is_closed(p):
            pend = getattr(self, "_cut_pending", None)
            if pend and pend[0] is it and pend[1] == (si, pi):
                pieces = split_poly(p, [pend[2], sp])
                self._clear_cut_marker()
                out = self.replace_item_polys(it, {(si, pi): pieces})
                self.scene.clearSelection()
                for o in out[-len(pieces):]:
                    o.setSelected(True)
                self.log(f"Trazo cerrado cortado en {len(pieces)} partes.")
                self.sync_layers()
            else:
                self._clear_cut_marker()
                self._cut_pending = (it, (si, pi), sp)
                q = _point_at(p, sp)
                pen = QtGui.QPen(QtGui.QColor("#e53935"))
                pen.setCosmetic(True)
                pen.setWidth(2)
                k = 6 / max(abs(self.canvas.transform().m11()), 1e-6)
                self._cut_marker = self.scene.addEllipse(q[0] - k / 2, q[1] - k / 2, k, k, pen)
                self._cut_marker.setZValue(300)
                self.statusBar().showMessage(
                    "Trazo cerrado: haz clic en un segundo punto del mismo trazo para separarlo "
                    "en dos (Esc para cancelar).", 6000)
            return
        pieces = split_poly(p, [sp])
        if len(pieces) < 2:
            self.statusBar().showMessage("Ese punto es el extremo del trazo: no hay nada que cortar.", 3000)
            return
        self._clear_cut_marker()
        out = self.replace_item_polys(it, {(si, pi): pieces})
        self.scene.clearSelection()
        for o in out[-len(pieces):]:
            o.setSelected(True)
        self.log("Trazo cortado en 2 partes.")
        self.sync_layers()

    def cut_along_line(self, x0, y0, x1, y1):
        """Cuchilla: corta todos los trazos que cruza la línea dibujada."""
        self._clear_cut_marker()
        seg = QtCore.QRectF(QtCore.QPointF(min(x0, x1), min(y0, y1)),
                            QtCore.QPointF(max(x0, x1), max(y0, y1))).adjusted(-0.01, -0.01, 0.01, 0.01)
        total = 0
        new_items = []
        for it in self._cut_targets():
            if not it.scene_rect().intersects(seg):
                continue
            cuts = {}
            for si, (c, polys) in enumerate(it.scene_shapes()):
                for pi, p in enumerate(polys):
                    hits = segment_hits(p, (x0, y0), (x1, y1))
                    if hits:
                        pieces = split_poly(p, hits)
                        if len(pieces) > 1:
                            cuts[(si, pi)] = pieces
                            total += len(pieces)
            if cuts:
                new_items += self.replace_item_polys(it, cuts)
        if total:
            self.scene.clearSelection()
            for o in new_items:
                o.setSelected(True)
            self.log(f"Cuchilla: {total} tramos resultantes.")
            self.sync_layers()
        else:
            self.statusBar().showMessage("La línea no cruzó ningún trazo.", 3000)

    def _clear_cut_marker(self):
        m = getattr(self, "_cut_marker", None)
        if m is not None:
            self.scene.removeItem(m)
        self._cut_marker = None
        self._cut_pending = None

    def refresh_transform_panel(self):
        self.canvas.viewport().update()
        sel = self.selected_items()
        if sel and not self._restoring:
            k = self.bed_index_of_item(sel[0])
            if k != self.bed_i:
                self.set_active_bed(k)
        self.refresh_image_panel()
        sel = self.selected_items()
        self.grp_obj.setEnabled(bool(sel))
        self._update_palette_marks()
        if not sel:
            self.lbl_obj.setText("—")
            return
        r = self.selection_rect(sel)
        self._updating = True
        b = self.beds[self.bed_index_at(r.center().x(), r.center().y())]
        self.sp_x.setValue(r.left() - b["ox"])
        self.sp_y.setValue(r.top() - b["oy"])       # con Y hacia arriba, top() = Y mínima
        self.sp_w.setValue(r.width())
        self.sp_h.setValue(r.height())
        self.lbl_obj.setText(sel[0].name if len(sel) == 1 else f"{len(sel)} objetos")
        self._updating = False

    def apply_transform_panel(self):
        if self._updating:
            return
        self._warn_locked(self.selected_items(), "mover ni escalar")
        sel = self.editable()
        if not sel:
            return
        r = self.selection_rect(sel)
        W, H = self.sp_w.value(), self.sp_h.value()
        wch = abs(W - r.width()) > 1e-3 and r.width() > 1e-6
        hch = abs(H - r.height()) > 1e-3 and r.height() > 1e-6
        if wch or hch:
            kx = W / r.width() if r.width() > 1e-6 else 1.0
            ky = H / r.height() if r.height() > 1e-6 else 1.0
            if self.chk_lock.isChecked():
                k = kx if wch else ky
                kx = ky = k
            self.scale_items(sel, kx, ky)
            r = self.selection_rect(sel)
        b = self.beds[self.bed_index_at(r.center().x(), r.center().y())]
        dx, dy = self.sp_x.value() + b["ox"] - r.left(), self.sp_y.value() + b["oy"] - r.top()
        for it in sel:
            it.moveBy(dx, dy)
        self.refresh_transform_panel()

    def scale_items(self, items, kx, ky):
        """Escala la selección en X y Y respecto a su esquina inferior izquierda."""
        r = self.selection_rect(items)
        ox, oy = r.left(), r.top()
        for it in items:
            r0 = it.scene_rect()
            t = it.transform()
            it.setTransform(QtGui.QTransform.fromScale(t.m11() * kx, t.m22() * ky))
            r1 = it.scene_rect()
            tx, ty = ox + (r0.left() - ox) * kx, oy + (r0.top() - oy) * ky
            it.moveBy(tx - r1.left(), ty - r1.top())

    def scale_item(self, it, kx, ky):
        """Escala en los ejes de la cama (X, Y) conservando la esquina inferior izquierda."""
        r0 = it.scene_rect()
        t = it.transform()
        it.setTransform(QtGui.QTransform.fromScale(t.m11() * kx, t.m22() * ky))
        r1 = it.scene_rect()
        it.moveBy(r0.left() - r1.left(), r0.top() - r1.top())

    def scale_percent(self):
        self._warn_locked(self.selected_items(), "escalar")
        sel = self.editable()
        for sp in (self.sp_sx, self.sp_sy):
            sp.interpretText()
        kx = self.sp_sx.value() / 100.0
        ky = kx if self.chk_lock.isChecked() else self.sp_sy.value() / 100.0
        if not sel or (abs(kx - 1) < 1e-9 and abs(ky - 1) < 1e-9):
            return
        self.scale_items(sel, kx, ky)
        self.sp_sx.setValue(100)
        self.sp_sy.setValue(100)
        self.refresh_transform_panel()

    def on_items_changed(self):
        if hasattr(self, "plate_tabs") and not self._restoring:
            self.plate_tabs.setTabText(self.plate_i, self._plate_label(self.plate_i))
        if not self._restoring:
            self._undo_timer.start()
            if hasattr(self, "act_undo"):
                self.act_undo.setEnabled(True)
        if not self._updating:
            self._panel_timer.start()
        if self.preview_item is not None:
            self.scene.removeItem(self.preview_item)
            self.preview_item = None
            self.act_preview.setChecked(False)
        self._est_timer.start()

    def update_estimate(self):
        job = self.bed_job()
        if not job:
            self.lbl_est.setText("Tiempo estimado: —")
            return
        t = estimate_time(job, self.cfg.rapid)
        self.lbl_est.setText(f"Tiempo estimado: {int(t // 60)} min {int(t % 60)} s "
                             f"(aprox., sin aceleraciones)")

    # ───────────────────────── deshacer / rehacer ─────────────────────────
    UNDO_MAX = 100

    def _item_sig(self, it):
        t, p = it.transform(), it.pos()
        if isinstance(it, ImageItem):
            return ("i", id(it.src), round(it.rect.width(), 4), round(p.x(), 4), round(p.y(), 4),
                    round(t.m11(), 6), round(t.m22(), 6), tuple(sorted(it.settings.__dict__.items())),
                    it.locked)
        return ("v", id(it.shapes), round(p.x(), 4), round(p.y(), 4), round(t.m11(), 6), round(t.m22(), 6),
                it.locked)

    def _signature(self):
        items = sorted((self._item_sig(i) for i in self.all_items()), key=repr)
        lays = tuple((l.color, l.speed, l.power, l.passes, l.enabled, l.show) for l in self.layers)
        beds = tuple((b["name"], b["machine"], b["ox"], b["oy"], bool(b.get("cut"))) for b in self.beds)
        return (tuple(items), lays, beds)

    def _capture(self):
        import copy
        import dataclasses
        items = []
        for it in self.all_items():
            t = it.transform()
            pos = (it.pos().x(), it.pos().y())
            if isinstance(it, ImageItem):
                items.append(("i", it.name, it.src, it.rect.width(), copy.copy(it.settings), pos,
                              (t.m11(), t.m22()), it.zValue(), it.locked))
            else:
                items.append(("v", it.name, list(it.shapes), None, set(it.hidden_colors), pos,
                              (t.m11(), t.m22()), it.zValue(), it.locked))
        return dict(items=items, layers=[dataclasses.replace(l) for l in self.layers],
                    beds=copy.deepcopy(self.beds), bed_i=self.bed_i,
                    sig=self._signature())

    def push_undo(self):
        if self._restoring:
            return
        sig = self._signature()
        if self._undo and self._undo[self._undo_i]["sig"] == sig:
            return
        del self._undo[self._undo_i + 1:]
        self._undo.append(self._capture())
        if len(self._undo) > 1 and not self._dirty:
            self._dirty = True
            self._update_title()
        if len(self._undo) > self.UNDO_MAX:
            self._undo.pop(0)
        self._undo_i = len(self._undo) - 1
        self._update_undo_actions()

    def _make_item(self, t, offset=(0.0, 0.0)):
        """Crea un objeto en la escena a partir de su registro (captura/portapapeles/proyecto)."""
        import copy
        kind, name, data, w, extra, pos, (sx, sy), z = t[:8]
        locked = t[8] if len(t) > 8 else False
        if kind == "i":
            it = ImageItem(name, data, w, copy.copy(extra))
        else:
            it = DesignItem(name, data)
            it.hidden_colors = set(extra)
        self.scene.addItem(it)
        it.setTransform(QtGui.QTransform.fromScale(sx, sy))
        it.setPos(pos[0] + offset[0], pos[1] + offset[1])
        it.setZValue(z)
        set_item_locked(it, locked)
        it.on_change = self.on_items_changed
        return it

    def _restore(self, st, shared_params=False):
        """shared_params=True (cambio de cama): velocidad/potencia/pasadas se toman del perfil
        compartido de la máquina; de la cama solo se recuperan orden, Mostrar y Salida."""
        import copy
        import dataclasses
        self._restoring = True
        try:
            self._clear_cut_marker()
            for it in self.all_items():
                self.scene.removeItem(it)
            if st.get("beds"):
                self.plates[self.plate_i]["beds"][:] = copy.deepcopy(st["beds"])
                self.plates[self.plate_i]["bed_i"] = st.get("bed_i", 0)
            for t in st["items"]:
                self._make_item(t)
            if shared_params:
                new = []
                for l in st["layers"]:
                    nl = self.layer_store.setdefault(l.color, Layer(l.color))
                    nl.enabled, nl.show = l.enabled, l.show
                    new.append(nl)
                self.layers = new
            else:
                self.layers = [dataclasses.replace(l) for l in st["layers"]]
                for l in self.layers:
                    self.layer_store[l.color] = l
            self.rebuild_layer_table()
            self.apply_layer_visibility()
            self._update_color_buttons()
            self.save_layer_profiles()
        finally:
            self._restoring = False
        st["sig"] = self._signature()     # los objetos nuevos tienen otra identidad
        self._activate_machine(self._bed_machine(self.bed)["id"])
        self.draw_bed()
        self._undo_timer.stop()
        self.refresh_transform_panel()
        self.update_estimate()
        self._update_undo_actions()

    def undo(self):
        self._undo_timer.stop()
        self.push_undo()            # guarda primero cualquier cambio pendiente
        if self._undo_i > 0:
            self._undo_i -= 1
            self._restore(self._undo[self._undo_i])
            self._mark_dirty()
            self.statusBar().showMessage("Deshecho", 1500)

    def redo(self):
        self._undo_timer.stop()
        if self._undo_i < len(self._undo) - 1:
            self._undo_i += 1
            self._restore(self._undo[self._undo_i])
            self._mark_dirty()
            self.statusBar().showMessage("Rehecho", 1500)

    def _update_undo_actions(self):
        if hasattr(self, "act_undo"):
            self.act_undo.setEnabled(self._undo_i > 0)
            self.act_redo.setEnabled(self._undo_i < len(self._undo) - 1)

    # ───────────────────────── camas (placas) ─────────────────────────
    def _save_current_plate(self):
        self._undo_timer.stop()
        self.push_undo()
        p = self.plates[self.plate_i]
        p["state"] = self._capture()
        p["undo"], p["undo_i"] = self._undo, self._undo_i

    def _plate_label(self, i):
        p = self.plates[i]
        if i == self.plate_i:
            n = len(self.all_items())
        else:
            n = len(p["state"]["items"]) if p["state"] else 0
        txt = f"{p['name']}  ({n})" if n else p["name"]
        nb = len(p["beds"])
        if nb > 1:
            done = sum(1 for b in p["beds"] if b.get("cut"))
            txt += f"  · {done}/{nb} ✓"
        elif p["beds"][0].get("cut"):
            txt += "  ✓"
        return txt

    def _refresh_plate_labels(self):
        if hasattr(self, "lbl_plate_machine"):
            self.lbl_plate_machine.setText(f"Máquina de «{self.bed['name']}»: ")
        for i in range(len(self.plates)):
            self.plate_tabs.setTabText(i, self._plate_label(i))
            lines = []
            for b in self.plates[i]["beds"]:
                m = self._bed_machine(b)
                lines.append(f"{'✓' if b.get('cut') else '○'} {b['name']}: {m['name']} "
                             f"({m['bed_w']:g} × {m['bed_h']:g} mm)")
            self.plate_tabs.setTabToolTip(i, "\n".join(lines) + "\nDoble clic para renombrar la hoja")

    def switch_plate(self, i):
        if i < 0 or i == self.plate_i or i >= len(self.plates):
            return
        self._save_current_plate()
        self.plate_i = i
        p = self.plates[i]
        self._activate_machine(self._bed_machine(self.bed)["id"])
        st = p["state"] or dict(items=[], layers=[], sig=None)
        self._restore(st, shared_params=True)
        self.draw_bed()
        self.fit_view()
        self.sync_layers()
        if p["undo"]:
            self._undo, self._undo_i = p["undo"], p["undo_i"]
            self._undo[self._undo_i]["sig"] = self._signature()   # objetos recreados
        else:
            self._undo, self._undo_i = [], -1
            self.push_undo()
        self._update_undo_actions()
        self._refresh_plate_labels()
        self.statusBar().showMessage(f"{p['name']} activa", 2000)

    def new_plate(self, name=None):
        self._save_current_plate()
        n = len(self.plates) + 1
        names = {p["name"] for p in self.plates}
        while f"Hoja {n}" in names:
            n += 1
        # la hoja nueva empieza con una cama de la misma máquina que la cama activa
        self.plates.append(dict(name=name or f"Hoja {n}", state=None, undo=None, undo_i=-1, bed_i=0,
                                beds=[self._new_bed_dict("Cama 1", self._bed_machine(self.bed)["id"])]))
        self.plate_tabs.addTab(self.plates[-1]["name"])
        self.plate_tabs.setCurrentIndex(len(self.plates) - 1)
        self._mark_dirty()

    def close_plate(self, i):
        if len(self.plates) < 2:
            QtWidgets.QMessageBox.information(self, APP_NAME, "Siempre debe quedar al menos una hoja.")
            return
        if i == self.plate_i:
            empty = not self.all_items()
        else:
            empty = not (self.plates[i]["state"] and self.plates[i]["state"]["items"])
        if not empty:
            r = QtWidgets.QMessageBox.question(
                self, APP_NAME, f"¿Cerrar «{self.plates[i]['name']}»? Su diseño se perderá.")
            if r != QtWidgets.QMessageBox.Yes:
                return
        if i == self.plate_i:
            j = i - 1 if i > 0 else 1
            self.plate_tabs.blockSignals(True)
            self.plate_tabs.setCurrentIndex(j)
            self.plate_tabs.blockSignals(False)
            self.switch_plate(j)
        self.plate_tabs.blockSignals(True)
        self.plates.pop(i)
        self.plate_tabs.removeTab(i)
        if self.plate_i > i:
            self.plate_i -= 1
        self.plate_tabs.setCurrentIndex(self.plate_i)
        self.plate_tabs.blockSignals(False)
        self._refresh_plate_labels()
        self._mark_dirty()

    def _plate_moved(self, a, b):
        self.plates.insert(b, self.plates.pop(a))
        self.plate_i = self.plate_tabs.currentIndex()

    def rename_plate(self, i):
        if i < 0:
            return
        name, ok = QtWidgets.QInputDialog.getText(self, "Renombrar hoja", "Nombre de la hoja:",
                                                  text=self.plates[i]["name"])
        if ok and name.strip():
            self.plates[i]["name"] = name.strip()
            self._refresh_plate_labels()
            self._mark_dirty()

    def plate_bed_jobs(self, i):
        """[(índice_cama, cama, trabajo en coordenadas de la cama)] de la hoja i."""
        import copy
        beds = self.plates[i]["beds"]
        if i == self.plate_i:
            return [(k, b, self.bed_job(k, layers=self._layers_for_bed(b, self.layers)))
                    for k, b in enumerate(beds)]
        st = self.plates[i]["state"]
        if not st or not st["items"]:
            return [(k, b, []) for k, b in enumerate(beds)]
        items = []
        for t in st["items"]:
            kind, name, data, w, extra, pos, (sx, sy), z = t[:8]
            it = ImageItem(name, data, w, copy.copy(extra)) if kind == "i" else DesignItem(name, data)
            it.setTransform(QtGui.QTransform.fromScale(sx, sy))
            it.setPos(*pos)
            items.append(it)
        return [(k, b, self.bed_job(k, items, beds, self._layers_for_bed(b, st["layers"])))
                for k, b in enumerate(beds)]

    def _layers_for_bed(self, b, layers):
        """Capas con los parámetros de la máquina de la cama b (orden, Mostrar y Salida de la hoja)."""
        store = self._profiles_of(self._bed_machine(b)["id"])
        out = []
        for l in layers:
            base = store.get(l.color, l)
            out.append(Layer(l.color, l.enabled, base.speed, base.power, base.passes, l.show, base.name))
        return out

    def _write_gcode(self, job, path, plate_name, machine=None):
        m = machine or self.cfg.machine()
        lines = generate_gcode(job, int(m["smax"]), (0.0, 0.0), (0.0, 0.0))
        lines.insert(6, f"; Machine: {m['name']} ({float(m['bed_w']):g} x {float(m['bed_h']):g} mm), "
                        f"bed: {plate_name}")
        with open(path, "w", encoding="ascii", errors="ignore") as f:
            f.write("\n".join(lines) + "\n")
        return len(lines)

    def _safe(self, txt):
        return re.sub(r"[^\w\-]+", "_", txt).strip("_") or "x"

    def export_all_plates(self):
        self._save_current_plate()
        jobs = []
        for i, p in enumerate(self.plates):
            for k, b, job in self.plate_bed_jobs(i):
                if job:
                    jobs.append((p, b, job))
        if not jobs:
            QtWidgets.QMessageBox.information(self, APP_NAME, "Ninguna cama tiene algo que exportar.")
            return
        pending = [j for j in jobs if not j[1].get("cut")]
        if len(pending) != len(jobs):
            box = QtWidgets.QMessageBox(self)
            box.setWindowTitle(APP_NAME)
            box.setText(f"Hay {len(jobs)} camas con trabajo; {len(jobs) - len(pending)} ya están "
                        "marcadas como cortadas.\n¿Qué quieres exportar?")
            b_pend = box.addButton(f"Solo pendientes ({len(pending)})", QtWidgets.QMessageBox.AcceptRole)
            b_all = box.addButton(f"Todas ({len(jobs)})", QtWidgets.QMessageBox.AcceptRole)
            box.addButton("Cancelar", QtWidgets.QMessageBox.RejectRole)
            box.exec_()
            if box.clickedButton() is b_pend:
                jobs = pending
            elif box.clickedButton() is not b_all:
                return
            if not jobs:
                return
        folder = QtWidgets.QFileDialog.getExistingDirectory(self, "Carpeta donde guardar los G-code")
        if not folder:
            return
        for k, (p, b, job) in enumerate(jobs, 1):
            mach = self._bed_machine(b)
            label = f"{p['name']} / {b['name']}"
            path = os.path.join(folder, f"{k:02d}_{self._safe(mach['name'])}_{self._safe(p['name'])}_"
                                        f"{self._safe(b['name'])}.gcode")
            n = self._write_gcode(job, path, label, mach)
            self.log(f"G-code guardado: {path} ({n} líneas)")
            if self.outside_note(job):
                self.log(f"   {label}: {self.outside_note(job)}")
        QtWidgets.QMessageBox.information(
            self, APP_NAME, f"Se exportaron {len(jobs)} archivos (uno por cama) en:\n{folder}\n\n"
            "Cada archivo lleva en su nombre la máquina de su cama.\n"
            "Recuerda: la Falcon lee el .gcode más reciente de la tarjeta; copia uno a la vez.")

    def open_preview(self):
        job = self.bed_job()
        if not job:
            QtWidgets.QMessageBox.information(self, APP_NAME,
                                              "No hay nada que previsualizar (¿capas sin salida?).")
            return
        self._preview = PreviewDialog(self, job)
        self._preview.show()

    def toggle_preview(self, on):
        if self.preview_item is not None:
            self.scene.removeItem(self.preview_item)
            self.preview_item = None
        if not on:
            return
        job = self.bed_job()
        if not job:
            self.act_preview.setChecked(False)
            return
        group = QtWidgets.QGraphicsItemGroup()
        travel = QtGui.QPainterPath()
        pos = QtCore.QPointF(0, 0)
        for op in job:
            if op.kind != "vector":
                continue
            lay = op.layer
            cut = QtGui.QPainterPath()
            for p in op.polys:
                travel.moveTo(pos)
                travel.lineTo(p[0, 0], p[0, 1])
                cut.moveTo(p[0, 0], p[0, 1])
                for x, y in p[1:]:
                    cut.lineTo(x, y)
                pos = QtCore.QPointF(p[-1, 0], p[-1, 1])
            pen = QtGui.QPen(QtGui.QColor(lay.color))
            pen.setCosmetic(True)
            pen.setWidth(3)
            ci = QtWidgets.QGraphicsPathItem(cut)
            ci.setPen(pen)
            ci.setOpacity(0.55)
            group.addToGroup(ci)
        pen = QtGui.QPen(QtGui.QColor("#e53935"))
        pen.setCosmetic(True)
        pen.setStyle(Qt.DashLine)
        ti = QtWidgets.QGraphicsPathItem(travel)
        ti.setPen(pen)
        group.addToGroup(ti)
        group.setZValue(50)
        self.scene.addItem(group)
        self.preview_item = group

    # ───────────────────────── G-code ─────────────────────────
    def prepare_job(self, for_machine=True):
        job = self.bed_job()
        if not job:
            QtWidgets.QMessageBox.information(self, APP_NAME,
                                              "No hay nada que cortar (¿capas desactivadas?).")
            return None
        mn, mx = job_bounds(job)
        relative = self.cmb_start.currentIndex() == 0
        if relative:
            start = self.status["wpos"][:2] if for_machine else [0.0, 0.0]
            offset = (start[0] - mn[0], start[1] - mn[1])
            home = tuple(start)
        else:
            offset, home = (0.0, 0.0), (0.0, 0.0)
            if mn[0] < -0.01 or mn[1] < -0.01 or mx[0] > self.cfg.bed_w + 0.01 or \
               mx[1] > self.cfg.bed_h + 0.01:
                r = QtWidgets.QMessageBox.warning(
                    self, APP_NAME, "Parte del diseño está fuera de la cama. ¿Continuar?",
                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
                if r != QtWidgets.QMessageBox.Yes:
                    return None
        return job, mn, mx, offset, home

    def export_gcode(self):
        """Exporta para la tarjeta SD/TF: siempre en coordenadas absolutas de la cama,
        con la cabecera '; Bounds:' para que la Falcon haga el encuadre con el primer pulso."""
        job = self.bed_job()
        if not job:
            QtWidgets.QMessageBox.information(self, APP_NAME,
                                              "No hay nada que exportar (¿capas desactivadas?).")
            return
        mn, mx = job_bounds(job)
        if mn[0] < -0.01 or mn[1] < -0.01 or mx[0] > self.cfg.bed_w + 0.01 or \
           mx[1] > self.cfg.bed_h + 0.01:
            r = QtWidgets.QMessageBox.warning(
                self, APP_NAME, "Parte del diseño está fuera de la cama. ¿Exportar de todas formas?",
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
            if r != QtWidgets.QMessageBox.Yes:
                return
        pname = self.bed["name"] if len(self.beds) == 1 else f"{self.plates[self.plate_i]['name']} - {self.bed['name']}"
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, f"Guardar G-code de «{pname}» para {self.cfg.machine()['name']}",
            f"{self._safe(self.cfg.machine()['name'])}_{self._safe(pname)}.gcode",
            "G-code (*.gcode *.nc *.gc)")
        if not path:
            return
        n = self._write_gcode(job, path, pname)
        self.log(f"G-code de {pname} guardado: {path} ({n} líneas). Coordenadas absolutas: el "
                 "trabajo queda en la cama en la misma posición que ves en pantalla.")
        if self.outside_note(job):
            self.log("   " + self.outside_note(job))

    # ───────────────────────── máquina ─────────────────────────
    def refresh_ports(self):
        self.cmb_port.clear()
        if serial is None:
            self.cmb_port.addItem("(instala pyserial)")
            return
        ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
        for p in ports:
            self.cmb_port.addItem(f"{p.device}  {p.description or ''}".strip(), p.device)
        if not ports:
            self.cmb_port.addItem("(sin puertos)")

    def toggle_connection(self):
        if self.link is not None:
            self.link.close_link()
            return
        port = self.cmb_port.currentData()
        if serial is None or not port:
            QtWidgets.QMessageBox.warning(self, APP_NAME, "Elige un puerto serial válido.")
            return
        self.link = GrblLink(port, self.cfg.baud)
        self.link.sig_log.connect(self.log)
        self.link.sig_status.connect(self.on_status)
        self.link.sig_progress.connect(self.on_progress)
        self.link.sig_connected.connect(self.on_connected)
        self.link.sig_setting.connect(self.on_grbl_setting)
        self.link.sig_job_done.connect(self.on_job_done)
        self.link.finished.connect(self.on_link_finished)
        self.btn_conn.setEnabled(False)
        self.link.start()

    def on_connected(self, ok):
        self.set_connected_ui(ok)
        self.btn_conn.setEnabled(True)
        self.btn_conn.setText("Desconectar" if ok else "Conectar")
        if not ok:
            self.head_item.setVisible(False)
            self.lbl_grbl.setText("—")
            self.lbl_state.setText("Desconectado")

    def on_link_finished(self):
        self.link = None
        self.on_connected(False)

    def set_connected_ui(self, ok):
        for b in (self.btn_frame, self.btn_start, self.btn_pause, self.btn_stop, self.cmd_edit):
            b.setEnabled(ok)

    def on_grbl_setting(self, num, val):
        self.grbl_settings[num] = val
        if num == 30:
            try:
                smax = int(float(val))
                if smax != self.cfg.smax:
                    self.cfg.set_machine_value("smax", smax)
                    self.log(f"ℹ Potencia máxima ajustada a S{smax} según $30 de la máquina.")
            except ValueError:
                pass
        if num == 32 and val.strip() != "1":
            self.log("⚠ $32 (modo láser) está desactivado. Actívalo con $32=1 "
                     "para que el láser se apague en los desplazamientos.")
            r = QtWidgets.QMessageBox.question(
                self, "Modo láser desactivado",
                "La máquina tiene $32=0. Sin modo láser, el haz puede quedar encendido "
                "durante los desplazamientos.\n\n¿Enviar $32=1 ahora?")
            if r == QtWidgets.QMessageBox.Yes:
                self.cmd("$32=1")

    def on_status(self, st):
        self.status = st
        x, y = st["wpos"][0], st["wpos"][1]
        self.lbl_grbl.setText(st["state"])
        self.lbl_pos.setText(f"X {x:.2f}   Y {y:.2f}")
        self.lbl_state.setText(f"{st['state']}   X {x:.1f}  Y {y:.1f}")
        self.head_item.setPos(self.bed["ox"] + x, self.bed["oy"] + y)
        self.head_item.setVisible(True)

    def on_progress(self, done, total):
        self.progress.setMaximum(max(total, 1))
        self.progress.setValue(done)

    def on_job_done(self, ok):
        self.btn_pause.setChecked(False)
        self.btn_start.setEnabled(True)
        if ok:
            self.log("✔ Trabajo terminado.")
        else:
            self.log("■ Trabajo detenido.")

    def cmd(self, line):
        if self.link:
            self.link.send_line(line)

    def send_console(self):
        t = self.cmd_edit.text().strip()
        if not t:
            return
        if t == "?":
            self.link.realtime(b"?")
        else:
            self.cmd(t)
        self.cmd_edit.clear()

    def jog(self, dx, dy):
        if not self.link:
            return
        s = float(self.cmb_step.currentText())
        self.link.send_line(f"$J=G91 G21 X{dx * s:.3f} Y{dy * s:.3f} F{self.sp_from_disp(self.sp_jogf.value())}")

    def frame_job(self):
        prep = self.prepare_job()
        if not prep:
            return
        job, mn, mx, offset, home = prep
        lines = frame_gcode(mn, mx, offset)
        lines.append(f"G0 X{home[0]:.3f} Y{home[1]:.3f}")
        self.link.send_lines(lines)

    def start_job(self):
        if self.link is None or self.link.in_job:
            return
        if self.status.get("state", "").startswith("Alarm"):
            QtWidgets.QMessageBox.warning(self, APP_NAME,
                                          "La máquina está en ALARMA. Usa 'Desbloquear ($X)'.")
            return
        prep = self.prepare_job()
        if not prep:
            return
        self._send(*prep)

    def _custom_prep(self, job):
        mn, mx = job_bounds(job)
        start = self.status["wpos"][:2] if self.link else [0.0, 0.0]
        return job, mn, mx, (start[0] - mn[0], start[1] - mn[1]), tuple(start)

    def send_custom_job(self, job, title="Trabajo"):
        if self.link is None:
            QtWidgets.QMessageBox.information(self, APP_NAME, "Conecta la máquina primero.")
            return
        if self.link.in_job:
            return
        self._send(*self._custom_prep(job), title=title)

    def frame_custom_job(self, job):
        if self.link is None:
            QtWidgets.QMessageBox.information(self, APP_NAME, "Conecta la máquina primero.")
            return
        job, mn, mx, offset, home = self._custom_prep(job)
        self.link.send_lines(frame_gcode(mn, mx, offset) + [f"G0 X{home[0]:.3f} Y{home[1]:.3f}"])

    def export_custom_job(self, job):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Guardar G-code", "test_material.gcode",
                                                        "G-code (*.gcode *.nc *.gc)")
        if path:
            mn, _ = job_bounds(job)
            lines = generate_gcode(job, self.cfg.smax, (-mn[0], -mn[1]), (0.0, 0.0))
            with open(path, "w", encoding="ascii", errors="ignore") as f:
                f.write("\n".join(lines) + "\n")
            self.log(f"G-code guardado: {path} ({len(lines)} líneas)")

    def _send(self, job, mn, mx, offset, home, title="Iniciar trabajo"):
        if self.link is None or self.link.in_job:
            return
        if self.status.get("state", "").startswith("Alarm"):
            QtWidgets.QMessageBox.warning(self, APP_NAME,
                                          "La máquina está en ALARMA. Usa 'Desbloquear ($X)'.")
            return
        lines = generate_gcode(job, self.cfg.smax, offset, home)
        t = estimate_time(job, self.cfg.rapid, offset)
        size = mx - mn
        title = f"{title} — {self.plates[self.plate_i]['name']}"
        r = QtWidgets.QMessageBox.question(
            self, title,
            f"Tamaño: {size[0]:.1f} × {size[1]:.1f} mm\n"
            f"Tiempo estimado: {int(t // 60)} min {int(t % 60)} s\n"
            f"Líneas de G-code: {len(lines)}\n\n"
            + (self.outside_note(job) + "\n\n" if self.outside_note(job) else "") +
            "Usa gafas de protección, ventila el área y no dejes la máquina sola.\n"
            "¿Iniciar?")
        if r != QtWidgets.QMessageBox.Yes:
            return
        self.btn_start.setEnabled(False)
        self.log(f"▶ Enviando trabajo ({len(lines)} líneas)…")
        self.link.start_job(lines)

    def toggle_pause(self, on):
        if not self.link:
            return
        if on:
            self.link.pause()
            self.btn_pause.setText("▶ Reanudar")
        else:
            self.link.resume()
            self.btn_pause.setText("❚❚ Pausar")

    def stop_job(self):
        if self.link:
            self.link.stop_job()
            self.btn_pause.setChecked(False)
            self.btn_start.setEnabled(True)

    def closeEvent(self, e):
        if not self.maybe_save():
            e.ignore()
            return
        if self.link is not None:
            if self.link.in_job:
                r = QtWidgets.QMessageBox.question(
                    self, APP_NAME, "Hay un trabajo en curso. ¿Detenerlo y salir?")
                if r != QtWidgets.QMessageBox.Yes:
                    e.ignore()
                    return
            self.link.close_link()
            self.link.wait(3000)
        try:
            self.scene.selectionChanged.disconnect()
        except TypeError:
            pass
        e.accept()


def migrate_linux_launcher():
    """Si se instaló cuando se llamaba LaserPy, cambia el acceso del menú a CutCAM."""
    if not sys.platform.startswith("linux"):
        return
    try:
        d = os.path.dirname(os.path.abspath(__file__))
        apps = os.path.expanduser("~/.local/share/applications")
        old = os.path.join(apps, "laserpy.desktop")
        venv_py = os.path.join(d, ".venv", "bin", "python")
        if not os.path.exists(old) or not os.path.exists(venv_py):
            return
        sh = os.path.join(d, "cutcam.sh")
        with open(sh, "w") as f:
            f.write(f'#!/usr/bin/env bash\nexec "{venv_py}" "{os.path.join(d, "cutcam.py")}" "$@"\n')
        os.chmod(sh, 0o755)
        with open(os.path.join(apps, "cutcam.desktop"), "w") as f:
            f.write("[Desktop Entry]\nType=Application\nName=CutCAM\n"
                    "Comment=CAM y control para corte y grabado láser (GRBL)\n"
                    f"Exec={sh} %F\nIcon=applications-graphics\nTerminal=false\n"
                    "Categories=Graphics;Engineering;\n"
                    "MimeType=image/svg+xml;application/pdf;image/png;image/jpeg;\n")
        os.remove(old)
    except OSError:
        pass


class UpdateWorker(QtCore.QThread):
    """Busca o instala actualizaciones en segundo plano (git y pip), sin congelar la ventana.
    Solo reinstala librerías si cambió requirements.txt desde la última vez."""
    progress = pyqtSignal(str)
    done = pyqtSignal(bool, object)

    def __init__(self, repo, mode):
        super().__init__()
        self.repo, self.mode = repo, mode

    def _run(self, args, timeout=600):
        import subprocess
        kw = {"creationflags": 0x08000000} if os.name == "nt" else {}   # sin ventanas de consola
        return subprocess.run(args, capture_output=True, text=True, timeout=timeout, **kw)

    def git(self, *args):
        return self._run(["git", "-C", self.repo, *args], timeout=120)

    def run(self):
        try:
            if self.mode == "check":
                r = self.git("fetch", "--quiet")
                if r.returncode != 0:
                    raise RuntimeError(r.stderr.strip() or "git fetch falló")
                behind = self.git("rev-list", "--count", "HEAD..@{u}").stdout.strip()
                behind = int(behind) if behind.isdigit() else 0
                log = self.git("log", "--oneline", "HEAD..@{u}").stdout.strip() if behind else ""
                self.done.emit(True, (behind, log))
                return
            p = self.git("pull", "--ff-only", "--quiet")
            if p.returncode != 0:
                raise RuntimeError((p.stdout + p.stderr).strip() or "git pull falló")
            req = os.path.join(self.repo, "requirements.txt")
            mark = os.path.join(sys.prefix, ".cutcam_requirements")
            try:
                cur = open(req, encoding="utf-8").read()
            except OSError:
                cur = ""
            try:
                prev = open(mark, encoding="utf-8").read()
            except OSError:
                prev = None
            if cur and cur != prev:
                self.progress.emit("Actualizando librerías… (puede tardar unos minutos)")
                r = self._run([sys.executable, "-m", "pip", "install", "-q", "--disable-pip-version-check",
                               "-r", req], timeout=1200)
                if r.returncode != 0:
                    raise RuntimeError(r.stderr.strip()[-1500:] or "pip falló")
                try:
                    with open(mark, "w", encoding="utf-8") as f:
                        f.write(cur)
                except OSError:
                    pass
                self.progress.emit("Aligerando la instalación…")
                self._run([sys.executable, os.path.join(self.repo, "aligerar.py")], timeout=600)
            self.done.emit(True, None)
        except Exception as e:
            self.done.emit(False, str(e))


def set_titlebar_dark(win, dark):
    """Pone clara u oscura la barra de título de una ventana, según el tema de CutCAM.
    Windows 10/11: atributo DWM de modo oscuro. Linux X11: pista _GTK_THEME_VARIANT para el
    gestor de ventanas (GNOME y similares). En Wayland la barra la dibuja el sistema."""
    try:
        wid = int(win.winId())
    except Exception:
        return
    if os.name == "nt":
        import ctypes
        val = ctypes.c_int(1 if dark else 0)
        dwm = ctypes.windll.dwmapi
        for attr in (20, 19):          # DWMWA_USE_IMMERSIVE_DARK_MODE (19 en Windows 10 antiguos)
            if dwm.DwmSetWindowAttribute(wid, attr, ctypes.byref(val), ctypes.sizeof(val)) == 0:
                break
        # que Windows redibuje el marco ya mismo
        ctypes.windll.user32.SetWindowPos(wid, 0, 0, 0, 0, 0, 0x0001 | 0x0002 | 0x0004 | 0x0020)
    elif sys.platform.startswith("linux") and QtGui.QGuiApplication.platformName() == "xcb":
        import shutil
        import subprocess
        if shutil.which("xprop"):
            subprocess.Popen(["xprop", "-id", str(wid), "-f", "_GTK_THEME_VARIANT", "8u", "-set",
                              "_GTK_THEME_VARIANT", "dark" if dark else "light"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class TitleBarTheme(QtCore.QObject):
    """Aplica el tema a la barra de título de cada ventana o diálogo que se abre."""

    def __init__(self, dark=False):
        super().__init__()
        self.dark = dark

    def apply_all(self):
        for w in QtWidgets.QApplication.topLevelWidgets():
            if w.isWindow() and w.isVisible() and w.windowType() in (Qt.Window, Qt.Dialog) \
                    and w.graphicsProxyWidget() is None:
                set_titlebar_dark(w, self.dark)

    def eventFilter(self, obj, ev):
        if ev.type() == QtCore.QEvent.Show and isinstance(obj, QtWidgets.QWidget) and obj.isWindow() \
                and obj.windowType() in (Qt.Window, Qt.Dialog) and obj.graphicsProxyWidget() is None:
            set_titlebar_dark(obj, self.dark)
        return False


def main():
    migrate_linux_launcher()
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setApplicationDisplayName(APP_NAME)
    w = MainWindow()
    w.showMaximized()
    if len(sys.argv) > 1:
        w.import_files(sys.argv[1:])
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()

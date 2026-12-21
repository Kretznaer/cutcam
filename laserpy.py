#!/usr/bin/env python3
"""Compatibilidad: el programa ahora se llama CutCAM (cutcam.py).
Este archivo existe para que los accesos creados con el nombre anterior sigan funcionando."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cutcam import main  # noqa: E402

if __name__ == "__main__":
    main()

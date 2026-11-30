#!/usr/bin/env python3
"""Gambar laporan versi IEEE (dua kolom): lebar kolom 3,45 in, lebar halaman 7,0 in.
Memakai fungsi yang sama dengan laporan/buat_gambar.py.   python laporan_ieee/buat_gambar_ieee.py"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "laporan"))
import buat_gambar as bg   # noqa: E402

bg.OUT = os.path.join(HERE, "gambar")
os.makedirs(bg.OUT, exist_ok=True)
bg.FULL, bg.HALF = 3.45, 3.45          # satu kolom
bg.gambar_tahap1()
bg.gambar_bode()
bg.gambar_tahap2_sinyal_spektrum()
bg.gambar_tahap3()
bg.FULL = 7.0                          # selebar halaman (figure*)
bg.gambar_tahap4()

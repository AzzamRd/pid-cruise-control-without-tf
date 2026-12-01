#!/usr/bin/env bash
# Script peluncur Simulator Web Interaktif PID Tanpa Fungsi Transfer (Cruise Control 1500 RPM)
# Kelompok Topik 3 — Sistem Pengaturan I (FIE 308) — S1 Fisika Universitas Airlangga

PORT=8086
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=================================================================="
echo "  BLACK-BOX PID CRUISE CONTROL SIMULATOR (TARGET 1500 RPM)"
echo "  Kelompok Topik 3 — Sistem Pengaturan I (S1 Fisika UNAIR)"
echo "=================================================================="
echo "Menjalankan server lokal pada direktori : $DIR"
echo "Buka browser Anda di                    : http://localhost:$PORT"
echo "Tekan Ctrl+C untuk menghentikan server."
echo "=================================================================="

python3 -m http.server "$PORT" --directory "$DIR"

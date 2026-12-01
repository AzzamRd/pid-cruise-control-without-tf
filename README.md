# Kontrol PID Tanpa Persamaan Laplace Fungsi Transfer — *Cruise Control* (`1500 RPM`)

Proyek Ujian Akhir Semester (UAS) Mata Kuliah **Sistem Pengaturan I (FIE 308)**  
Program Studi S-1 Fisika, Fakultas Sains dan Teknologi, **Universitas Airlangga** (2026)  
**Dosen Pengampu:** Dr. Imam Sapuan, M.Si. & Yhosep Gita Yhun Yhuwana, M.Si.

---

## Ringkasan Proyek

Proyek ini menjelaskan **konsep, langkah-langkah sistematis, penalaan empiris (*tuning*), dan implementasi sistem kontrol PID pada proses nyata yang tidak diketahui persamaan Laplace Fungsi Transfer $G(s)$-nya** (*model-free / black-box PID*), dengan studi kasus:

* **Aplikasi / Sistem:** Pengaturan Kecepatan Motor / *Cruise Control*
* **Target (*Set Point*):** Putaran stabil **`1500 RPM`**
* **Sensor (*Feedback*):** *Rotary Encoder* / *Tachometer*
* **Aktuator:** *Driver* motor PWM (`0–255`) / *Throttle* gas (`0–100%`)
* **Gangguan (*Disturbance*):** Tanjakan jalan, turunan, gesekan, dan perubahan beban berat

> **Demo Simulator Web Interaktif (GitHub Pages):**  
> [Buka Black-Box PID Cruise Control Simulator](https://azzamrd.github.io/pid-cruise-control-without-tf/simulasi/)

---

## Anggota Kelompok

| No | NIM | Nama Mahasiswa |
| :---: | :---: | :--- |
| 1 | `182241052` | **Caroline Putri Kadri** |
| 2 | `182241015` | **Naufal Lutfian Hakim** |
| 3 | `182241043` | **Hendra Maulana** |
| 4 | `182231066` | **Fahrunnisak Lailatul Isnaini** |
| 5 | `182241038` | **Dina Renanti Sitompul** |
| 6 | `182241025` | **Dwi Safaatin** |
| 7 | `182221041` | **Muhammad Azzam Rahmadani** |

---

## Struktur Repositori

| Folder / Berkas | Deskripsi |
| :--- | :--- |
| [`laporan/laporan_uas_pid_cruise_control.pdf`](laporan/laporan_uas_pid_cruise_control.pdf) | **Laporan Lengkap PDF** (27 halaman, standar format Departemen Fisika UNAIR) beserta sumber LaTeX [`.tex`](laporan/laporan_uas_pid_cruise_control.tex) |
| [`simulasi/`](simulasi/) | **Simulator Web Interaktif (*Offline-Ready*)** — Animasi kendaraan pada jalan miring dinamis, takometer, slider $K_p, K_i, K_d$, 5 preset uji, tombol gangguan, dan profil jalan otomatis 45 detik |
| [`kode/simulasi_cruise_control_blackbox.py`](kode/simulasi_cruise_control_blackbox.py) | Skrip Python eksperimen *Hidden Black-Box Plant* + *Model-Free PID* (menghasilkan 4 grafik 300 DPI) |
| [`kode/pid_cruise_control_arduino.ino`](kode/pid_cruise_control_arduino.ino) | Implementasi kode C++/Arduino (*Rotary Encoder* interrupt, LPF, *Derivative-on-Measurement*, *Anti-Windup*, PWM 8-bit) |
| [`kode/test_simulation.py`](kode/test_simulation.py) | 5 unit test otomatis verifikasi kinerja *Cruise Control* & proteksi *Anti-Windup* |
| [`referensi/`](referensi/) | Acuan teori *model-free PID*, rumus empiris Slide 25 & Ziegler-Nichols Tipe 1/2, serta spesifikasi 4 skenario uji |
| [`presentasi/`](presentasi/) | Ruang bahan tayang presentasi kelompok |
| [`tugas_pid_tanpa_fungsi_alih_cruise_control.md`](tugas_pid_tanpa_fungsi_alih_cruise_control.md) | Dokumen penugasan & penjelasan konsep dasar |
| [`masterplan_proyek_uas_pid_cruise_control.md`](masterplan_proyek_uas_pid_cruise_control.md) | Masterplan kerja tim, storyboard presentasi, dan bank pertanyaan Q&A |

---

## Hasil Eksperimen Utama (Tanpa Persamaan Laplace $G(s)$)

1. **Skenario 1 (*Open-Loop Bump Test*):** Pembacaan Kurva Reaksi S menghasilkan $L = 0{,}299\,\text{s}$, $T = 2{,}183\,\text{s}$, $K = 30{,}0\,\text{RPM/\%}$ (Z-N Tipe 1: $K_p=0{,}292, K_i=0{,}487, K_d=0{,}0437$). Tanpa umpan balik, tanjakan $+10^\circ$ membuat kecepatan anjlok permanen ke **`991,0 RPM`**.
2. **Skenario 2 (*Trial & Error* P $\to$ PD $\to$ PI $\to$ PID):** P & PD menyisakan $e_{ss} = 205{,}9\,\text{RPM}$ di tanjakan $+8^\circ$, sedangkan **PID Optimal ($K_p=0{,}20, K_i=0{,}15, K_d=0{,}06$)** mencapai $t_r = 1{,}22\,\text{s}$, $M_p = 2{,}27\%$, $t_s = 3{,}48\,\text{s}$, drop maksimum $5{,}50\%$, waktu pulih $1{,}62\,\text{s}$, dan $e_{ss} = 0{,}0\,\text{RPM}$.
3. **Skenario 3 (Osilasi Kritis Z-N Tipe 2):** Tanpa tabel Routh-Hurwitz, eksperimen sensor menghasilkan $K_u = 0{,}415$ dan $T_u = 1{,}305\,\text{s}$ (Z-N baku: $K_p=0{,}249, K_i=0{,}382, K_d=0{,}0406$).
4. **Skenario 4 (Profil Jalan Nyata 45 detik & *Anti-Windup*):** Mode *open-loop* melayang `872–1771 RPM`, sedangkan PID mengunci **`1500,0 RPM`**. Proteksi *Anti-Windup* saat tanjakan ekstrem jenuh `100%` menekan lonjakan pemulihan dari `2491,8 RPM (+66,1%)` menjadi aman di `1570,3 RPM (+4,7%)`.

![Progresi Tuning P PD PI PID](kode/grafik_02_perbandingan_p_pd_pi_pid.png)
![Uji Profil Jalan Nyata dan Anti-Windup](kode/grafik_04_uji_gangguan_dan_antiwindup.png)

---

## Cara Menjalankan Lokal

### 1. Simulasi & Unit Test Python
```bash
pip install numpy scipy matplotlib
python3 kode/simulasi_cruise_control_blackbox.py
python3 -m unittest discover -s kode -p "test_*.py" -v
```

### 2. Simulator Web Interaktif
```bash
bash simulasi/run_simulasi.sh
# Buka di browser: http://localhost:8086
```
Atau buka langsung berkas `simulasi/index.html` di browser tanpa koneksi internet.

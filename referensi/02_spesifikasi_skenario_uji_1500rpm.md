# Spesifikasi Skenario Uji & Eksperimen *Cruise Control* (`1500 RPM`)

**Dokumen Fase 1 — Acuan Tunggal untuk Fase 2 (`kode/`, `dataset/`, `simulasi/`) & Fase 3 (`presentasi/`, `laporan/`)**  
**Topik Kelompok (No. 3):** Kecepatan Motor / *Cruise Control* (`1500 RPM`)

---

## 1. Filosofi Desain Eksperimen (*Hidden Black-Box Plant*)

Untuk membuktikan konsep tugas — yakni **penerapan PID tanpa mengetahui persamaan Laplace Fungsi Transfer $G(s)$** — simulasi Python (`kode/`) dan simulator web (`simulasi/`) dirancang dengan pemisahan ketat:

1. **Sisi *Plant* (Kotak Hitam Tersembunyi):**
   * Merepresentasikan dinamika fisis kendaraan/motor nyata yang mengandung:
     * Inersia putar + beban massa yang dapat berubah,
     * Jeda respons aktuator (*dead time* $\tau_d$ & *actuator lag* *driver/throttle*),
     * Hambatan gesekan viskos + hambatan aerodinamika non-linear ($\propto \omega^2$),
     * Beban gangguan eksternal (tanjakan jalan $\theta(t)$, gesekan berlebih, dan beban berat),
     * Derau (*noise*) ringan pada pembacaan *Rotary Encoder / Tachometer*,
     * Batas saturasi aktuator *throttle* / PWM ($0\text{--}100\%$).
2. **Sisi Kontroler PID (Buta terhadap Model *Plant*):**
   * Algoritma PID **sama sekali tidak membaca parameter internal plant** (tidak ada rumus $G(s)$, tidak ada $m, b, J$).
   * Kontroler **hanya** menerima sinyal `current_rpm` dari sensor dan mengeluarkan perintah `throttle_pct` (`0–100%`) ke aktuator berdasarkan $K_p, K_i, K_d$ hasil penalaan empiris.

---

## 2. Daftar 4 Skenario Uji Standar

Seluruh grafik di `kode/`, log CSV di `dataset/`, dan preset di `simulasi/` mengacu pada 4 skenario berikut:

### Skenario 1: Uji Terbuka (*Open-Loop Bump Test* — Kurva Reaksi S)
* **Tujuan:** Mempraktikkan **Langkah 2** (*Open-Loop Check*) untuk memeriksa polaritas, membaca waktu tunda semu ($L$), konstanta waktu ($T$), dan penguatan statis ($K$) secara grafis tanpa persamaan Laplace — sekaligus membuktikan bahwa mode *open-loop* gagal total menghadapi tanjakan.
* **Prosedur:**
  * Kontroler PID dimatikan (*manual throttle*).
  * Pada $t = 2\,\text{s}$, *throttle* dinaikkan mendadak dari $0\%$ ke $50\%$ ($\Delta u = 50\%$) di jalan datar hingga mencapai keadaan tunak.
  * Dari kurva respon RPM terhadap waktu, tarik garis singgung pada titik belok tercuram $\to$ ukur $L$, $T$, dan $K = \Delta \text{RPM} / \Delta u$ $\to$ hitung rekomendasi awal $K_p, K_i, K_d$ dengan rumus **Ziegler-Nichols Tipe 1**.
  * Uji tambahan: saat RPM sudah stabil di $50\%$ *throttle*, berikan gangguan tanjakan $10^\circ$ dan amati anjloknya kecepatan secara permanen karena tidak ada umpan balik.
* **Output Target:** `dataset/01_open_loop_bump_test.csv` dan `Grafik 1` (Kurva Reaksi S + garis singgung $L, T$).

---

### Skenario 2: Penalaan Bertahap (*Trial & Error* Sesuai Pedoman Slide 25)
* **Tujuan:** Mempraktikkan **Langkah 3A** untuk membandingkan kinerja 4 konfigurasi kontroler pada target **`1500 RPM`** dengan gangguan tanjakan $8^\circ$ masuk pada $t = 12\,\text{s}$:
  1. **Kontroler P saja ($K_p$ aktif, $K_i = 0, K_d = 0$):** Respon cepat naik, tetapi menyisakan *steady-state error* permanen di jalan datar dan semakin melorot tajam saat masuk tanjakan.
  2. **Kontroler PD ($K_p, K_d$ aktif, $K_i = 0$):** Lonjakan (*overshoot*) lebih teredam dibanding P murni, namun tetap menyisakan *steady-state error* di tanjakan.
  3. **Kontroler PI ($K_p, K_i$ aktif, $K_d = 0$):** Berhasil mengeliminasi *steady-state error* hingga tepat **`1500 RPM`** baik di jalan datar maupun tanjakan, tetapi masih menyisakan sedikit *overshoot* saat start/transisi.
  4. **Kontroler PID Optimal ($K_p, K_i, K_d$ tertala):** Waktu naik cepat, *overshoot* sangat rendah/nol, dan tetap mengunci tepat **`1500 RPM`** saat menanjak.
* **Output Target:** `dataset/02_perbandingan_p_pd_pi_pid.csv` dan `Grafik 2` (Komparasi 4 kurva RPM & bukaan *throttle*).

---

### Skenario 3: Eksperimen Osilasi Kritis (*Ziegler-Nichols* Tipe 2 — $K_u, T_u$)
* **Tujuan:** Mempraktikkan **Langkah 3C** (*Closed-Loop Ultimate Gain*) secara eksperimental langsung dari sinyal *tachometer* tanpa tabel Routh-Hurwitz.
* **Prosedur:**
  * Set $K_i = 0$ dan $K_d = 0$ pada target `1500 RPM`.
  * Naikkan $K_p$ secara bertahap hingga kurva RPM berosilasi sinusoidal stabil terus-menerus.
  * Ukur langsung dari grafik: **$K_u$** (nilai $K_p$ saat osilasi stabil) dan **$T_u$** (jarak waktu antar dua puncak gelombang).
  * Hitung parameter PID mentah dengan rumus baku Z-N ($0{,}6 K_u$, $0{,}5 T_u$, $0{,}125 T_u$), lalu bandingkan responsnya dengan **PID *Fine-Tuned*** (yang menurunkan *overshoot* agresif khas Z-N agar nyaman untuk *Cruise Control*).
* **Output Target:** `dataset/03_ziegler_nichols_osilasi_ku.csv` dan `Grafik 3` (Kurva osilasi $K_u, T_u$ + komparasi Z-N baku vs *fine-tuned*).

---

### Skenario 4: Profil Jalan Nyata (*Disturbance Rejection*) & Uji *Anti-Windup*
* **Tujuan:** Mempraktikkan **Langkah 4** — menguji ketangguhan kontroler PID diskrit terhadap rangkaian gangguan nyata yang terus berubah pada target **`1500 RPM`**:

| Rentang Waktu | Kondisi Jalan & Beban | Gangguan Aktif | Perilaku PID yang Diharapkan |
| :---: | :--- | :--- | :--- |
| $0\text{--}10\,\text{s}$ | Start & Jalan Datar | Normal ($\theta = 0^\circ$) | Akselerasi mulus menuju `1500 RPM`, *overshoot* $< 5\%$, $e_{ss} = 0$. |
| $10\text{--}20\,\text{s}$ | **Tanjakan Sedang** | $\theta = +8^\circ$ | RPM turun sesaat lalu suku **I** menaikkan *throttle* hingga kembali tepat ke `1500 RPM`. |
| $20\text{--}30\,\text{s}$ | **Beban Berat + Gesekan Tinggi** | Beban $+40\%$, gesekan $+50\%$ | *Throttle* menyesuaikan lebih tinggi, putaran tetap bertahan di `1500 RPM`. |
| $30\text{--}38\,\text{s}$ | **Turunan Jalan** | $\theta = -6^\circ$ | Suku **D** menahan lonjakan awal dan suku **I** menurunkan *throttle* ke level rendah hingga stabil `1500 RPM`. |
| $38\text{--}45\,\text{s}$ | Kembali Jalan Datar | Normal ($\theta = 0^\circ$) | Putaran kembali tenang dan stabil di `1500 RPM`. |

* **Sub-Uji *Anti-Windup* (Tanjakan Ekstrem):**
  * Diberikan tanjakan sangat curam ($\theta = +18^\circ$) sementara sehingga *throttle* jenuh mentok di `100%` dan RPM tidak mampu mencapai `1500 RPM`.
  * Membandingkan respon saat tanjakan selesai antara **PID Tanpa *Anti-Windup*** (terjadi lonjakan liar jauh di atas `1500 RPM`) vs **PID Dengan *Anti-Windup*** (kembali mulus dan aman ke `1500 RPM`).
* **Output Target:** `dataset/04_uji_gangguan_dan_antiwindup.csv` dan `Grafik 4` (Profil gangguan multi-tahap + panel perbandingan *Anti-Windup*).

---

## 3. Target Kriteria Performa (Metrik Evaluasi Kuantitatif)

Untuk menentukan apakah hasil penalaan PID pada *Cruise Control* (`1500 RPM`) sudah optimal, seluruh skenario diukur menggunakan 6 metrik standar berikut:

| Metrik Kinerja | Simbol | Target Optimal *Cruise Control* | Makna Fisik bagi Pengendara |
| :--- | :---: | :---: | :--- |
| **Waktu Naik (10%–90%)** | $t_r$ | $< 3{,}0\,\text{s}$ | Akselerasi awal terasa responsif, tidak lemot |
| **Lonjakan Maksimum** | $M_p$ | $< 5\%$ ($< 1575\,\text{RPM}$) | Tidak terasa "ngegas keblabasan" saat mencapai target |
| **Waktu Menetap ($\pm 2\%$)** | $t_s$ | $< 6{,}0\,\text{s}$ | Putaran cepat tenang di pita $1470\text{--}1530\,\text{RPM}$ |
| **Galat Keadaan Tunak** | $e_{ss}$ | $\approx 0\,\text{RPM}$ ($< 0{,}5\%$) | Kecepatan benar-benar terkunci presisi di `1500 RPM` |
| **Penurunan RPM Maks. saat Tanjakan** | $\Delta\text{RPM}_{\text{drop}}$ | $< 10\%$ ($> 1350\,\text{RPM}$) | Kendaraan tidak terasa "ngeden" berat saat awal tanjakan |
| **Waktu Pemulihan Gangguan** | $t_{\text{rec}}$ | $< 5{,}0\,\text{s}$ | Cepat kembali ke `1500 RPM` setelah masuk tanjakan/beban |

---

## 4. Template Koordinasi Grup WA (Konfirmasi Pembagian Peran & Jadwal Minggu Ini)

Draft pesan siap pakai untuk mengonfirmasi kesepakatan 7 anggota di grup WA:

> Halo teman-teman kelompok Topik 3 (*Kecepatan Motor / Cruise Control 1500 RPM*), izin membagikan draft pembagian bagian tugas & presentasi minggu ini biar kita cepat selesai:
> 1. **Fahrunnisak** — Sesi 1: Pembuka, konsep PID (analogi 3 kacamata waktu & kelemahan ON-OFF), aplikasi nyata, & urgensi *model-free PID* + koordinasi jadwal presentasi.
> 2. **Caroline** — Sesi 2: Spesifikasi Topik 3 (`1500 RPM`, *Rotary Encoder*, *Driver/Throttle*, & gangguan tanjakan/gesekan/beban) + diagram blok.
> 3. **Naufal** — Sesi 3: Langkah 1–2 (*Black-Box Mapping* & uji *Open-Loop Bump Test* / kurva reaksi).
> 4. **Dina** — Sesi 4: Langkah 3A (Penalaan manual *Trial & Error* P $\to$ PD $\to$ PI $\to$ PID sesuai pedoman Slide 25).
> 5. **Dwi** — Sesi 5: Langkah 3B–C (*Ziegler-Nichols* empiris Kurva Reaksi $L, T$ & Osilasi Kritis $K_u, T_u$ tanpa Laplace).
> 6. **Hendra** — Sesi 6: Langkah 4 (Implementasi mikrokontroler diskrit, *Anti-Windup*, & respon di profil jalan nyata) + finishing slide.
> 7. **Azzam** — Sesi 7: Pembuatan simulator Python + Web interaktif (*live demo* uji tanjakan/beban `1500 RPM`) & penutup.
>
> Tolong dicek ya, kalau ada yang mau tukar bagian boleh banget. Sekalian info hari & jam kosong kalian di minggu ini (Kamis/Jumat/Sabtu) biar segera kita ajukan slot presentasinya. Makasih!

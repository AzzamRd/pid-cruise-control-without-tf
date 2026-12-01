# Masterplan Eksekusi Proyek UAS: Kontrol PID Tanpa Persamaan Laplace Fungsi Transfer

**Mata Kuliah:** Sistem Pengaturan I (FIE 308) — S1 Fisika, Universitas Airlangga  
**Topik Kelompok (No. 3):** Kecepatan Motor / *Cruise Control* (`1500 RPM`)  
**Periode Eksekusi:** Minggu Ini (1 – 6 Desember 2026)  
**Dokumen Acuan Tugas:** [tugas_pid_tanpa_fungsi_alih_cruise_control.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/tugas_pid_tanpa_fungsi_alih_cruise_control.md)

---

## 1. Visi, Tujuan, & Fokus Pembeda Proyek

Proyek ini bertujuan menjawab secara tuntas tantangan utama tugas UAS: **bagaimana merancang, menala (*tuning*), dan mengimplementasikan kontroler PID pada sistem fisik nyata (*black-box*) yang tidak diketahui persamaan Laplace Fungsi Transfer $G(s)$-nya**, dengan studi kasus **Kecepatan Motor / *Cruise Control* (`1500 RPM`)**.

### Posisi Kajian Terhadap Materi Kuliah & Klarifikasi Ruang Lingkup
* **Di Kuliah Sebelumnya (Dr. Imam Sapuan):** Fungsi alih $G(s)$ diketahui $\to$ disusun $T(s)$ tertutup $\to$ disimulasikan di *Okawa Denshi* $\to$ ditala menggunakan tabel pedoman Slide 25.
* **Pada Proyek UAS Ini (Realita Lapangan):** Fungsi alih $G(s)$ **tidak diketahui** karena beban kendaraan berubah, kemiringan jalan berubah-ubah, gesekan tidak tetap, dan sistem bersifat non-linear. Oleh karena itu, penalaan $K_p, K_i, K_d$ dilakukan secara **eksperimental berbasis respon sensor langsung (*Rotary Encoder / Tachometer*) dan sinyal aktuator (*Driver Motor / Throttle Gas*)**.
* **Klarifikasi Penting Tim (Anti-Salah Fokus):**
  1. **Bukan *Full* Perhitungan Aljabar Laplace:** Karena $G(s)$ tidak diketahui, tim **tidak** melakukan penurunan $T(s) = \frac{C(s)G(s)}{1+C(s)G(s)}$ atau tabel Routh-Hurwitz. Perhitungan yang ditampilkan adalah **perhitungan empiris dari grafik respon** (membaca $L, T$ atau $K_u, T_u$ untuk menghitung $K_p, K_i, K_d$) serta **hitungan diskrit error** ($e[k] = 1500 - \text{RPM}[k]$).
  2. **Tidak Wajib Mencari Dataset Eksternal:** Tugas ini bukan *Machine Learning*, sehingga tidak butuh dataset besar dari luar. Data kurva respon uji coba dihasilkan langsung oleh skrip simulasi Python kelompok sendiri (disimpan ringkas ke `dataset/` sebagai bukti empiris untuk grafik & tabel).
  3. **Komunikasi Konsep yang Mudah Dipahami:** Seluruh anggota menyepakati narasi intuitif **"PID = Otak Pengemudi Otomatis dengan 3 Kacamata Waktu"** ($P$ = kondisi *sekarang*, $I$ = ingatan *masa lalu* agar tahan tanjakan, $D$ = rem prediksi *masa depan* agar tidak *overshoot*).

### Peta Aplikasi Nyata PID & Posisi Topik Kelompok
Sebagai konteks pembuka presentasi bahwa >90% sistem kendali industri memakai PID tanpa menurunkan persamaan Laplace:
* **Otomotif & Transportasi *(Fokus Kelompok Ini — Topik #3)*:** *Cruise Control* mobil / pengatur kecepatan motor (`1500 RPM`), sistem traksi/EV.
* **Termal / Suhu:** 3D Printer (*hotend/bed*), inkubator bayi ($37^\circ\text{C}$ tanpa *overshoot*), mesin kopi *espresso*, AC *inverter*.
* **Robotika & Dirgantara:** Drone/*quadcopter* penstabil sudut, gimbal kamera, robot *line follower*, *self-balancing robot*, lengan servo CNC.
* **Industri Proses & Laboratorium Fisika:** Kontrol level air tangki & tekanan *boiler* PLTU, kontrol pH reaktor, penstabil suhu dioda laser (TEC), hingga kontrol posisi skala nanometer pada AFM/STM.

### Target Kualitas Keluaran (*Deliverables*)
Karena instruksi membebaskan eksplorasi **dengan media apa saja**, luaran proyek dibagi menjadi **Output Wajib** dan **Output Nilai Tambah**:
* **Output Wajib (Diminta Langsung oleh Instruksi Tugas):**
  1. **Sesi Presentasi Kelompok Minggu Ini (`presentasi/`):** Menjelaskan hakikat PID & perbedaannya dengan kontrol ON-OFF, 4 langkah operasional *model-free PID*, penalaan empiris (*Trial & Error* & *Ziegler-Nichols*), serta aplikasi **Topik 3 (*Cruise Control* `1500 RPM`)** untuk 7 pembicara.
  2. **Slide Presentasi Visual (`.pptx` / `.pdf`):** Berisi diagram blok *black-box*, alur langkah, grafik respon, dan cuplikan kode implementasi.
* **Output Nilai Tambah (Memperkuat Nilai Eksplorasi & Demo Dosen):**
  3. **Simulator Web Interaktif (`simulasi/`):** Demo *live* pengendalian motor / mobil *Cruise Control* (`1500 RPM`) tanpa menampilkan model Laplace (*Black-Box Mode*), lengkap dengan *slider* $K_p, K_i, K_d$ dan tombol gangguan tanjakan, beban berat, serta gesekan.
  4. **Skrip, Dataset Log, & Grafik Komputasi Python (`kode/` & `dataset/`):** Simulasi skenario uji *Open-Loop Bump Test*, penalaan empiris (*Trial & Error* & Z-N), perbandingan P vs PD vs PI vs PID, demonstrasi *Anti-Windup*, serta log CSV pendukung.
  5. **Naskah Laporan Ringkas (`laporan/`):** Dokumen pendamping (LaTeX/PDF atau Markdown) berisi konsep lengkap, analisis skenario gangguan, dan panduan Q&A jika dosen meminta unggahan berkas arsip.

---

## 2. Arsitektur Folder Target di `03_proyek_cbl/uas/`

Agar seluruh aset, kode simulasi, dan bahan presentasi rapi mengikuti standar repositori mata kuliah, direktori kerja ditata sebagai berikut:

```text
03_proyek_cbl/uas/
├── README.md                                       <-- Panduan ruang kerja & alur data
├── tugas_pid_tanpa_fungsi_alih_cruise_control.md   <-- Spesifikasi tugas, topik, & konsep dasar
├── masterplan_proyek_uas_pid_cruise_control.md     <-- Dokumen masterplan & jadwal tim (file ini)
│
├── dataset/                                        <-- Data mentah & log eksperimen (.csv / .json)
│   └── (bump test Kurva S, data Ku/Tu, log gangguan tanjakan)
│
├── kode/                                           <-- Skrip Python eksperimen, C++/Arduino, & aset grafik
│   └── (simulasi_cruise_control_blackbox.py, pid_arduino.ino, grafik 300 DPI)
│
├── simulasi/                                       <-- Media Eksplorasi Utama: Web App Interaktif
│   └── (index.html, style.css, app.js, run_simulasi.sh)
│
├── laporan/                                        <-- Penulisan naskah laporan (.tex / .pdf / .md)
│
├── presentasi/                                     <-- Bahan tayang presentasi minggu ini (.pptx / .pdf)
│
└── referensi/                                      <-- Jurnal, datasheet sensor/aktuator, & rujukan luar
```

---

## 3. Rancangan Pembagian Peran Tim (7 Anggota)

Berikut **rekomendasi pembagian peran kerja dan peran presentasi** untuk ke-7 anggota kelompok agar pengerjaan cepat selesai dalam minggu ini dan setiap anggota menguasai bagian masing-masing *(dapat disesuaikan berdasarkan kesepakatan grup)*:

| No | NIM | Nama Mahasiswa | Fokus Peran Kerja (Produksi) | Fokus Bagian Presentasi |
| :---: | :---: | :--- | :--- | :--- |
| 1 | `182231066` | **Fahrunnisak Lailatul Isnaini** | **Koordinator Jadwal & Materi Konsep** — Mengoordinasikan jadwal presentasi kelompok ke dosen & menyusun kerangka latar belakang *model-free PID*. | **Sesi 1:** Pembuka, urgensi PID tanpa fungsi transfer Laplace, & pengantar sistem *black-box*. |
| 2 | `182241052` | **Caroline Putri Kadri** | **Desainer Arsitektur Sistem & Diagram** — Menyusun diagram blok *Cruise Control* (Topik 3) & definisi variabel kontrol. | **Sesi 2:** Spesifikasi Topik 3 (`1500 RPM`, *Encoder/Tachometer*, *Driver/Throttle*, & jenis gangguan). |
| 3 | `182241015` | **Naufal Lutfian Hakim** | **Penyusun Langkah Operasional (Langkah 1–2)** — Mendokumentasikan pemetaan sinyal & prosedur *Open-Loop Bump Test* (kurva reaksi). | **Sesi 3:** Langkah 1 & 2 (*Black-Box Mapping*, uji respon terbuka, polaritas, *delay*, & derau sensor). |
| 4 | `182241038` | **Dina Renanti Sitompul** | **Analis Metode Tuning Manual (Langkah 3A)** — Menyusun skenario & penjelasan *tuning* bertahap $K_p \to K_i \to K_d$ sesuai pedoman Slide 25. | **Sesi 4:** Langkah 3A (*Trial & Error* terarah: peran P, efek D sebagai rem, peran I mengunci `1500 RPM`). |
| 5 | `182241025` | **Dwi Safaatin** | **Analis Tuning Empiris Z-N (Langkah 3B–C)** — Menyusun prosedur *Ziegler-Nichols* Kurva Reaksi ($L, T$) & Osilasi Kritis ($K_u, T_u$) tanpa Laplace. | **Sesi 5:** Langkah 3B–C (Bagaimana mencari $K_u, T_u$ langsung dari respon osilasi sensor nyata). |
| 6 | `182241043` | **Hendra Maulana** | **Pengembang Implementasi Digital & Slide** — Menyusun kode mikrokontroler (C++/Arduino), proteksi *Anti-Windup*, & merapikan tata letak slide presentasi. | **Sesi 6:** Langkah 4 (Diskretisasi mikrokontroler $T_s$, *Anti-Windup*, & respon menghadapi gangguan tanjakan). |
| 7 | `182221041` | **Muhammad Azzam Rahmadani** | **Lead Simulator Python & Web Interaktif** — Membangun simulator interaktif *Cruise Control* (`1500 RPM`), grafik analisis Python, & integrasi demo. | **Sesi 7:** Demo *live* simulator (uji tanjakan/beban/tuning langsung) & rangkuman kesimpulan. |

---

## 4. Roadmap Eksekusi (Timeline Minggu Ini: 1 – 6 Desember 2026)

Karena presentasi dijadwalkan **dalam minggu ini**, pelaksanaan dibagi menjadi 4 fase padat dengan durasi 5–6 hari:

```mermaid
gantt
    title Masterplan Eksekusi Tugas UAS PID Tanpa Fungsi Transfer (Minggu Ini)
    dateFormat  YYYY-MM-DD
    section Fase 1: Fondasi & Konsep
    Finalisasi Konsep & Pembagian Tugas 7 Anggota :f1a, 2026-12-01, 1d
    Penetapan Skenario Uji Gangguan 1500 RPM      :f1b, 2026-12-01, 1d
    section Fase 2: Simulasi & Media
    Skrip Python & Grafik Tuning Empiris (kode/)  :f2a, 2026-12-02, 1d
    Simulator Web Interaktif Cruise Control       :f2b, 2026-12-02, 2d
    section Fase 3: Slide & Integrasi
    Penyusunan Slide Presentasi & Kode Arduino    :f3a, 2026-12-03, 1d
    Review Materi & Integrasi Demo ke Slide       :f3b, 2026-12-03, 1d
    section Fase 4: Gladi & Presentasi
    Gladi Resik 7 Pembicara & Persiapan Q&A       :f4a, 2026-12-04, 1d
    Pelaksanaan Presentasi (Sesuai Slot Dosen)    :f4b, 2026-12-05, 2d
```

### Rincian Aktivitas & Output per Fase

#### Fase 1: Finalisasi Konsep, Referensi, & Spesifikasi Uji *(Selasa, 1 Desember 2026 — Selesai secara Teknis, Tinggal Konfirmasi Grup WA)*
* **Aktivitas:**
  1. Menyusun referensi teori *model-free PID*, rumus empiris (Slide 25, Z-N Tipe 1 & 2), dan prinsip fisis komponen Topik #3 $\to$ [01_referensi_pid_model_free_dan_komponen.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/referensi/01_referensi_pid_model_free_dan_komponen.md).
  2. Mengunci 4 skenario eksperimen standar `1500 RPM`, metrik evaluasi, dan template pesan koordinasi WA $\to$ [02_spesifikasi_skenario_uji_1500rpm.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/referensi/02_spesifikasi_skenario_uji_1500rpm.md).
  3. Koordinasi grup WA: mengirim template pembagian peran 7 anggota & mendata jadwal kelonggaran untuk presentasi minggu ini.
* **Output:** Paket referensi & spesifikasi uji Fase 1 rampung; siap masuk Fase 2 (`kode/` & `simulasi/`).

#### Fase 2: Pembangunan Simulator & Grafik Eksperimental *(Rabu – Kamis, 2–3 Desember 2026)*
* **Aktivitas:**
  1. **Skrip Python (`kode/` & `dataset/`):**
     * Membuat model *plant* kendaraan/motor nyata yang **disembunyikan** dari algoritma kontroler (*black-box* dengan non-linearitas hambatan udara + torsi + perubahan kemiringan jalan $\theta(t)$).
     * Mengekspor ringkasan data respon uji coba ke folder `dataset/` (CSV opsional sebagai bukti empiris untuk konsistensi tabel hitungan di laporan & slide).
     * Menghasilkan 4 grafik kunci beresolusi tinggi:
       - **Grafik 1:** *Open-Loop Bump Test* (menunjukkan perubahan kecepatan terhadap throttle tetap serta pengaruh kemiringan jalan tanpa kendali).
       - **Grafik 2:** Proses *Tuning* Empiris ($K_p$ saja $\to$ *steady-state error* saat menanjak; $K_p + K_i$ $\to$ error hilang di `1500 RPM`; PID penuh $\to$ respon cepat dan minim lonjakan).
       - **Grafik 3:** Penemuan $K_u$ dan $T_u$ secara eksperimental (osilasi kontinu tanpa Routh-Hurwitz).
       - **Grafik 4:** Uji Ketahanan Gangguan (*Disturbance Rejection*): jalan datar $\to$ tanjakan curam $\to$ beban bertambah $\to$ jalan turun, memperlihatkan PID mempertahankan `1500 RPM`.
  2. **Simulator Web Interaktif (`simulasi/`):**
     * Antarmuka visual modern (dashboard gelap seperti simulator UTS) menampilkan animasi motor/mobil menaiki jalan datar/tanjakan, jarum takometer (`0–2500 RPM`), grafik *real-time* RPM vs Target `1500 RPM`, dan grafik bukaan *Throttle* (`0–100%`).
     * Slider tuning $K_p, K_i, K_d$ + tombol uji cepat (*Preset Open-Loop*, *P-Only*, *Osilasi Z-N*, *PID Optimal*, serta tombol gangguan *Tanjakan Jalan*, *Beban Berat*, *Gesekan Tinggi*).
* **Output:** Skrip Python berjalan mulus + 4 grafik 300 DPI + Simulator web siap didemokan *offline/localhost*.

#### Fase 3: Penyusunan Deck Presentasi & Dokumentasi *(Kamis, 3 Desember 2026)*
* **Aktivitas:**
  1. Merangkai slide presentasi ringkas (target **12–14 slide** agar efisien untuk ~15–20 menit).
  2. Memasukkan diagram blok *black-box*, tabel langkah tuning, grafik hasil Python, cuplikan kode mikrokontroler (`Anti-Windup`), dan penanda kapan beralih ke **Demo Simulator Web**.
* **Output:** File presentasi `.pptx` / `.pdf` dan ringkasan naskah di `laporan/`.

#### Fase 4: Gladi Resik, Persiapan Q&A, & Presentasi *(Jumat – Minggu, 4–6 Desember 2026)*
* **Aktivitas:**
  1. Gladi resik internal (minimal 1x *online meeting* / luring singkat): memastikan perpindahan antar 7 pembicara mulus (~2 menit per orang) dan demo simulator lancar.
  2. Mengajukan jadwal presentasi ke dosen sesuai kesepakatan waktu kelompok.
  3. Presentasi resmi dan sesi tanya jawab.

---

## 5. Rancangan Alur Presentasi (*Storyboard* 15–20 Menit untuk 7 Orang)

| Slide | Judul Slide | Pembicara | Poin Penyampaian Kunci |
| :---: | :--- | :--- | :--- |
| **1** | Judul & Profil Kelompok | Sesi 1 (Fahrunnisak) | Salam, identitas 7 anggota, judul tugas & topik No. 3 (*Cruise Control*). |
| **2** | Apa Itu PID, Kelemahan ON-OFF, & Aplikasi Nyata | Sesi 1 (Fahrunnisak) | Analogi supir mobil ("3 Kacamata Waktu" P-I-D), mengapa kontrol ON-OFF tersentak, & contoh aplikasi nyata (Otomotif, Suhu, Drone, Industri, Alat Lab). |
| **3** | Masalah Nyata: Mengapa Tanpa Fungsi Transfer & Prinsip *Model-Free PID* | Sesi 1 (Fahrunnisak) | Perbedaan ideal ($G(s)$ diketahui) vs lapangan (non-linear & berubah); PID cukup bekerja dari $e(t) = r(t) - y(t)$ di domain waktu. |
| **4** | Studi Kasus: *Cruise Control* (`1500 RPM`) | Sesi 2 (Caroline) | Diagram blok sistem: Target `1500 RPM`, Sensor *Rotary Encoder*, Aktuator *Driver/Throttle*, Gangguan jalan. |
| **5** | Langkah 1 & 2: Pemetaan & *Open-Loop Bump Test* | Sesi 3 (Naufal) | Cek polaritas aksi, ukur waktu tunda (*delay*), dan amati penurunan RPM drastis saat menanjak tanpa kontroler. |
| **6** | Langkah 3A: Penalaan Manual (*Trial & Error*) | Sesi 4 (Dina) | Alur $K_p \to K_i \to K_d$ berpedoman tabel pengaruh parameter; mengapa P saja selalu gagal menaklukkan tanjakan. |
| **7** | Langkah 3B: *Ziegler-Nichols* Kurva Reaksi (Tipe 1) | Sesi 5 (Dwi) | Cara menarik garis singgung kurva S untuk mendapatkan nilai $L$ dan $T$ secara grafis tanpa aljabar Laplace. |
| **8** | Langkah 3C: *Ziegler-Nichols* Osilasi Kritis (Tipe 2) | Sesi 5 (Dwi) | Menaikkan $K_p$ hingga osilasi stabil di takometer untuk membaca langsung $K_u$ dan $T_u$ dari grafik sensor. |
| **9** | Langkah 4: Diskretisasi Digital & *Anti-Windup* | Sesi 6 (Hendra) | Implementasi ke mikrokontroler ($T_s$), pembatasan PWM/throttle, *anti-windup*, & filter *noise* untuk D. |
| **10** | Peran P, I, D pada Skenario Jalan Nyata | Sesi 6 (Hendra) | Grafik skenario: Start $\to$ Datar `1500 RPM` $\to$ Tanjakan curam $\to$ Turunan (bagaimana I & D saling bekerja). |
| **11** | **DEMO LANGSUNG SIMULATOR INTERAKTIF** | Sesi 7 (Azzam) | Simulasi *live*: Start mode Open-Loop $\to$ P-only gagal di tanjakan $\to$ aktifkan PID penuh $\to$ uji gangguan berat! |
| **12** | Kesimpulan & Penutup | Sesi 7 (Azzam) | 3 poin kesimpulan utama & buka sesi diskusi/tanya jawab. |

---

## 6. Bank Pertanyaan Antisipasi Uji Dosen (Persiapan Q&A)

Setiap anggota wajib memahami jawaban inti atas pertanyaan-pertanyaan kritis berikut:

1. **Q:** *Jika fungsi transfer $G(s)$ tidak diketahui, dari mana kontroler tahu seberapa besar harus membuka throttle gas?*  
   **A:** Kontroler PID bekerja murni di **domain waktu** berdasarkan galat seketika $e(t) = r(t) - y(t)$. Ia tidak membutuhkan model matematis $G(s)$; cukup membaca output sensor *encoder* saat ini dibandingkan target `1500 RPM` dan langsung mengoreksi PWM/throttle.

2. **Q:** *Mengapa Kontroler P saja tidak cukup saat mobil *Cruise Control* melewati tanjakan panjang?*  
   **A:** Untuk melawan gaya berat tambahan saat menanjak ($mg\sin\theta$), throttle butuh bukaan ekstra permanen. Karena aksi P adalah $u_P = K_p \cdot e(t)$, agar $u_P > 0$, **harus ada sisa error $e(t) > 0$**. Akibatnya putaran akan selalu tertahan di bawah `1500 RPM` (terjadi *steady-state error*). Hanya aksi **Integral ($I$)** yang dapat mempertahankan tambahan bukaan gas meskipun error sudah kembali menjadi $0$.

3. **Q:** *Apa bahayanya memasang $K_d$ besar pada sensor *Rotary Encoder / Tachometer* nyata?*  
   **A:** Sinyal encoder berbasis pulsa diskrit rentan memiliki *noise* cuplikan kecepatan tinggi. Karena aksi derivatif menghitung $\frac{\Delta e}{\Delta t}$, perubahan *noise* kecil dalam $\Delta t$ sangat singkat akan dikuatkan besar-besaran menjadi sentakan (*spike*) yang membuat driver motor bergetar/panas. Solusinya adalah nilai $K_d$ moderat dan menambahkan *low-pass filter*.

4. **Q:** *Apa itu *Integral Anti-Windup* dan kapan terjadinya pada *Cruise Control*?*  
   **A:** Saat tanjakan sangat curam sehingga throttle sudah mentok maksimal $100\%$, motor tetap belum sanggup mencapai `1500 RPM`. Jika suku Integral terus menjumlahkan error (*windup*), nilainya menjadi sangat besar. Begitu tanjakan berakhir, mobil akan melesat melonjak liar jauh di atas `1500 RPM`. *Anti-windup* menghentikan akumulasi I ketika aktuator sudah jenuh di batas maksimum.

5. **Q:** *Bagaimana cara melakukan Ziegler-Nichols Tipe 2 jika persamaan karakteristik Routh-Hurwitz tidak diketahui?*  
   **A:** Dilakukan secara **eksperimental langsung pada sistem nyata**: matikan $I$ dan $D$, lalu naikkan $K_p$ sedikit demi sedikit sambil mengamati grafik tachometer hingga sistem berosilasi sinusoidal stabil. Nilai $K_p$ saat itu dicatat sebagai $K_u$, dan periode gelombang antar puncak diukur dengan stopwatch/grafik sebagai $T_u$.

6. **Q:** *Mengapa tidak pakai kontrol saklar ON-OFF saja untuk mengatur putaran `1500 RPM`?*  
   **A:** Kontrol ON-OFF hanya mengenal gas penuh ($100\%$) atau lepas gas total ($0\%$). Akibatnya putaran akan terus melonjak melewati target lalu anjlok drastis berulang-ulang (*limit cycle oscillation*) dan cepat merusak komponen mekanis/driver. PID mengatur bukaan gas secara **kontinu dan halus**.

7. **Q:** *Apakah penerapan PID tanpa fungsi transfer membutuhkan pengumpulan dataset besar terlebih dahulu?*  
   **A:** **Tidak.** PID bekerja langsung berbasis *feedback real-time* dan tidak melatih model *machine learning*. "Data" yang diperlukan hanyalah kurva respon uji coba singkat (misalnya grafik *open-loop bump test* atau grafik osilasi $K_u, T_u$) untuk menghitung atau menyetel nilai awal $K_p, K_i, K_d$.

---

## 7. Checklist Kesiapan Akhir Sebelum Presentasi

- [ ] Seluruh 7 anggota sudah memilih/mengonfirmasi jadwal presentasi untuk dilaporkan ke dosen.
- [ ] Kode Python simulasi di `03_proyek_cbl/uas/kode/` berjalan tanpa error dan menghasilkan grafik yang jelas.
- [ ] Simulator web di `03_proyek_cbl/uas/simulasi/` dapat dibuka lancar di browser laptop presentasi (tanpa ketergantungan internet).
- [ ] Slide presentasi telah ditinjau bersama seluruh anggota (`CAROLINE`, `NAUFAL`, `HENDRA`, `FAHRUNNISAK`, `DINA`, `DWI`, `AZZAM`).
- [ ] Gladi resik pembagian bicara (~15–20 menit total) dan simulasi tanya jawab sudah dijalankan.

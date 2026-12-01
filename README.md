# Ruang Kerja Proyek UAS: Kontrol PID Tanpa Fungsi Transfer (*Cruise Control*)

Direktori ini berisi lingkungan kerja terstruktur untuk penyelesaian tugas proyek UAS kelompok **Topik No. 3: Kecepatan Motor / *Cruise Control* (`1500 RPM`)**.

---

## Struktur Lingkungan Kerja

| Folder / Berkas | Fungsi Utama | Contoh Isi yang Ditempatkan |
| :--- | :--- | :--- |
| [tugas_pid_tanpa_fungsi_alih_cruise_control.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/tugas_pid_tanpa_fungsi_alih_cruise_control.md) | Dokumen spesifikasi penugasan, daftar anggota, dan konsep dasar | Ketentuan soal (29/11/2026), profil 7 anggota, konsep 4 langkah *model-free PID* |
| [masterplan_proyek_uas_pid_cruise_control.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/masterplan_proyek_uas_pid_cruise_control.md) | Peta kerja mingguan & pembagian peran tim | Rencana 4 fase (1–6 Des 2026), peran 7 anggota, *storyboard* slide, bank Q&A |
| [dataset/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/dataset) | Data numerik hasil uji coba/eksperimen empiris (`.csv`, `.json`) | Data *open-loop bump test* (Kurva S), data log osilasi kritis ($K_u, T_u$), data uji tanjakan/beban |
| [kode/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/kode) | Skrip komputasi Python & kode kontroler nyata | Simulasi *black-box* Python (`control`/`scipy`), ekstraksi parameter Z-N, skrip C++/Arduino (*Anti-Windup*) |
| [simulasi/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/simulasi) | Media eksplorasi interaktif berbasis web | Dashboard HTML/CSS/JS *Cruise Control* `1500 RPM` + tombol gangguan tanjakan & beban |
| [laporan/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/laporan) | Penulisan naskah laporan & dokumentasi tertulis | Naskah LaTeX (`.tex`), hasil kompilasi PDF (`.pdf`), serta salinan grafik 300 DPI |
| [presentasi/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/presentasi) | Bahan tayang presentasi minggu ini | Slide `.pptx` / Beamer `.pdf`, skrip generator PPTX, dan catatan pembicara |
| [referensi/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/referensi) | Pustaka acuan eksternal & lembar data komponen | Paper/artikel Ziegler-Nichols empiris, datasheet *Rotary Encoder* / *Motor Driver*, catatan literatur |

---

## Alur Kerja Antarfolder (*Data & Asset Flow*)

1. **`referensi/` $\to$ `laporan/` & `kode/`**: Teori *tuning* tanpa Laplace dan spesifikasi sensor/aktuator menjadi dasar pemodelan di `kode/` dan penulisan di `laporan/`.
2. **`kode/` $\to$ `dataset/`**: Skrip Python menghasilkan atau memproses data pengujian empiris (*bump test*, osilasi $K_u$, uji gangguan tanjakan) ke dalam `dataset/`.
3. **`kode/` & `dataset/` $\to$ `laporan/` & `presentasi/`**: Grafik hasil simulasi dan analisis tabel metrik masuk ke naskah `laporan/` dan slide `presentasi/`.
4. **`simulasi/` $\to$ `presentasi/`**: Demo *live* aplikasi web digunakan pada bagian akhir presentasi.

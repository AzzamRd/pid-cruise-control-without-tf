# Ruang Kerja Proyek UAS: Kontrol PID Tanpa Fungsi Transfer (*Cruise Control*)

Direktori ini berisi lingkungan kerja terstruktur untuk penyelesaian tugas proyek UAS kelompok **Topik No. 3: Kecepatan Motor / *Cruise Control* (`1500 RPM`)**.

---

## Struktur Lingkungan Kerja

| Folder / Berkas | Fungsi Utama | Contoh Isi yang Ditempatkan |
| :--- | :--- | :--- |
| [tugas_pid_tanpa_fungsi_alih_cruise_control.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/tugas_pid_tanpa_fungsi_alih_cruise_control.md) | Dokumen spesifikasi penugasan, daftar anggota, dan konsep dasar | Ketentuan soal (29/11/2026), profil 7 anggota, konsep 4 langkah *model-free PID* |
| [masterplan_proyek_uas_pid_cruise_control.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/masterplan_proyek_uas_pid_cruise_control.md) | Peta kerja mingguan & pembagian peran tim | Rencana 4 fase (1–6 Des 2026), peran 7 anggota, *storyboard* slide, bank Q&A |
| [kode/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/kode) | Skrip komputasi Python, grafik 300 DPI, & kode kontroler nyata | Simulasi *black-box* Python, ekstraksi parameter Z-N, skrip C++/Arduino (*Anti-Windup*) |
| [simulasi/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/simulasi) | Media eksplorasi interaktif berbasis web | Dashboard HTML/CSS/JS *Cruise Control* `1500 RPM` + tombol gangguan tanjakan & beban |
| [laporan/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/laporan) | Penulisan naskah laporan & dokumentasi tertulis | Naskah LaTeX (`.tex`), hasil kompilasi PDF (`.pdf`), serta salinan grafik 300 DPI |
| [presentasi/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/presentasi) | Bahan tayang presentasi minggu ini | Slide `.pptx` / Beamer `.pdf`, skrip generator PPTX, dan catatan pembicara |
| [referensi/](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/referensi) | Pustaka acuan, teori *model-free PID*, & spesifikasi uji | [01_referensi_pid_model_free_dan_komponen.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/referensi/01_referensi_pid_model_free_dan_komponen.md), [02_spesifikasi_skenario_uji_1500rpm.md](file:///home/azzam/Documents/sistem/03_proyek_cbl/uas/referensi/02_spesifikasi_skenario_uji_1500rpm.md) |

---

## Alur Kerja Antarfolder (*Asset Flow*)

1. **`referensi/` $\to$ `laporan/` & `kode/`**: Teori *tuning* tanpa Laplace, spesifikasi komponen, dan 4 skenario uji menjadi acuan pemodelan di `kode/` dan penulisan di `laporan/`.
2. **`kode/` $\to$ `laporan/` & `presentasi/`**: Skrip Python menghasilkan grafik 300 DPI dan tabel metrik kuantitatif langsung untuk `laporan/` dan slide `presentasi/`.
3. **`simulasi/` $\to$ `presentasi/`**: Demo *live* aplikasi web digunakan pada sesi penutup presentasi.

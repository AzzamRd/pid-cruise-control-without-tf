# Tugas UAS / Case-Based Learning: Kontrol PID pada Proses Tanpa Persamaan Laplace Fungsi Transfer

**Mata Kuliah:** Sistem Pengaturan I (FIE 308) — S1 Fisika, Universitas Airlangga  
**Tanggal Penugasan:** 29 November 2026  
**Topik Kelompok (No. 3):** Kecepatan Motor / *Cruise Control*

---

## 1. Deskripsi Penugasan Resmi

Mengacu pada instruksi tugas yang disampaikan di grup mata kuliah (29/11/2026):

> *"Tugas sistem pengaturan: Jelaskan konsep (langkah-langkahnya) dan penggunaan sistem kontrol PID pada suatu proses yang tidak diketahui persamaan Laplace Fungsi Transfer-nya, berikan contoh penjelasan dan aplikasinya! Silakan peserta yang ikut mata kuliah ini dibagi menjadi 4 kelompok. Contoh aplikasi pada masing-masing kelompok tidak boleh sama. Silakan dieksplorasi dengan media apa saja. Silakan dijadwalkan dalam minggu ini untuk presentasi sesuai waktu kelonggaran masing-masing kelompok."*

### Ketentuan Utama:
1. **Fokus Kajian:** Konsep, langkah-langkah sistematis, dan penerapan kontroler PID pada sistem nyata (*black-box* / proses empiris) yang **tidak memiliki model matematis persamaan Laplace / Fungsi Transfer $G(s)$**.
2. **Pembagian Kelompok:** Peserta mata kuliah dibagi menjadi **4 kelompok** dengan topik aplikasi berbeda untuk setiap kelompok.
3. **Media Eksplorasi:** Bebas menggunakan media apa saja (simulasi web interaktif, Python, diagram alir, kode mikrokontroler, video/animasi, maupun slide presentasi).
4. **Target Jadwal:** Presentasi dijadwalkan **dalam minggu ini** menyesuaikan waktu kelonggaran masing-masing kelompok.

---

## 2. Identitas Anggota & Topik Kelompok (Poin 3)

### A. Daftar Anggota Kelompok (7 Mahasiswa)

| No | NIM | Nama Mahasiswa |
| :---: | :---: | :--- |
| 1 | `182241052` | **Caroline Putri Kadri** |
| 2 | `182241015` | **Naufal Lutfian Hakim** |
| 3 | `182241043` | **Hendra Maulana** |
| 4 | `182231066` | **Fahrunnisak Lailatul Isnaini** |
| 5 | `182241038` | **Dina Renanti Sitompul** |
| 6 | `182241025` | **Dwi Safaatin** |
| 7 | `182221041` | **Muhammad Azzam Rahmadani** |

### B. Topik Aplikasi Kelompok

Berdasarkan tabel pembagian topik kelompok, kelompok ini mendapatkan **Topik Nomor 3** dengan spesifikasi komponen kendali sebagai berikut:

| No | Aplikasi / Sistem | Target (*Set Point*) | Sensor (*Feedback*) | Aktuator | Gangguan (*Disturbance*) |
| :---: | :--- | :--- | :--- | :--- | :--- |
| **3** | **Kecepatan Motor / *Cruise Control*** | Putaran stabil (misal **`1500 RPM`**) | *Rotary Encoder* / *Tachometer* | *Driver* motor / *Throttle* gas | Tanjakan jalan, gesekan, dan beban berat terus berubah |

---

## 3. Mengapa Sistem Kontrol PID Tetap Bisa Bekerja Tanpa Fungsi Transfer $G(s)$?

Pada materi kuliah sebelumnya (bagian perancangan PID berbasis *Okawa Denshi*), kita menggunakan fungsi alih plant $G(s)$ yang sudah diketahui secara matematis untuk menurunkan fungsi alih lingkar tertutup $T(s)$ dan menguji responnya di simulator.

Namun, di dunia nyata dan industri, **banyak proses fisis tidak diketahui persamaan Laplace-nya** karena:
1. **Kompleksitas dan Non-linearitas Tinggi:** Misalnya gaya hambat aerodinamika kendaraan ($\propto v^2$), gesekan mekanis yang berubah seiring suhu/keausan, atau karakteristik katup/aktuator yang tidak linier.
2. **Parameter Tidak Diketahui atau Selalu Berubah (*Time-Varying*):** Pada *Cruise Control* atau motor penggerak, massa muatan berubah-ubah, sudut kemiringan jalan berubah setiap saat, dan tegangan suplai bisa berfluktuasi.
3. **Proses Terlalu Rumit untuk Dimodelkan dari Prinsip Pertama:** Menurunkan persamaan diferensial seluruh subsistem mesin/mekanis sering kali tidak praktis atau terlalu mahal waktunya.

**Kunci Konsep *Model-Free PID*:**  
Secara matematis di domain waktu, kontroler PID **tidak membutuhkan persamaan $G(s)$ untuk beroperasi**:
$$u(t) = K_p \, e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}$$
dengan sinyal galat:
$$e(t) = r(t) - y(t)$$

Kontroler hanya perlu mengetahui **target (*Set Point*) $r(t)$** dan **pembacaan sensor aktual $y(t)$** secara *real-time*. Plant diperlakukan sebagai **kotak hitam (*black-box*)**: kontroler memberi sinyal aksi $u(t)$ ke aktuator, mengamati reaksi keluaran $y(t)$ dari sensor, lalu menyesuaikan aksi kendali hingga $e(t) \to 0$.

```text
                       Plant Tidak Diketahui G(s) = ??? (Black-Box)
                                            |
   r(t) = 1500 RPM       e(t)        u(t)   v           Gangguan d(t) (Tanjakan/Beban)
  ---------------->( + )---->[ PID ]---->[ Aktuator ]---->(+)---->[ Motor / Kendaraan ]---+---> y(t) (RPM)
                     ^ -                 Driver/Throttle   |                              |
                     |                                                                    |
                     +----------------------[ Sensor: Encoder / Tachometer ]<-------------+
```

---

## 4. Langkah-Langkah Penggunaan & Penalaan (*Tuning*) PID Tanpa Fungsi Transfer

Karena $G(s)$ tidak diketahui, kita tidak bisa menghitung Routh-Hurwitz atau menebak pole-zero secara analitik. Sebagai gantinya, penalaan $K_p, K_i, K_d$ dilakukan melalui **langkah eksperimental (berbasis data respons langsung dari sistem nyata)**:

### Langkah 1: Identifikasi Arsitektur & Sinyal Sistem (*Black-Box Mapping*)
1. Tetapkan **Variabel Target (*Set Point*, $r$)**: Nilai acuan yang ingin dipertahankan (contoh: `1500 RPM`).
2. Tetapkan **Sensor Umpan Balik ($y$)**: Mengukur keluaran aktual secara kontinu dan mengonversinya menjadi satuan yang sama dengan *Set Point* (contoh: pulsa *Rotary Encoder* dikonversi menjadi `RPM`).
3. Tetapkan **Aktuator & Batas Operasinya ($u$)**: Menentukan rentang sinyal kendali (contoh: sinyal PWM `0–255` ke *driver* motor atau sudut bukaan *throttle* `0–100%`).
4. Identifikasi **Sumber Gangguan (*Disturbance*)**: Mengetahui faktor luar yang mengganggu kestabilan keluaran (tanjakan, gesekan, perubahan beban).

### Langkah 2: Uji Respon Awal (*Open-Loop Check / Bump Test*)
Sebelum mengaktifkan PID, sistem diuji secara manual (*open-loop*) pada kondisi aman untuk melihat perilaku dasar *plant*:
* Memberikan input konstan kecil (misal *throttle* 30% atau PWM 80) lalu merekam grafik kecepatan terhadap waktu.
* Mengamati: apakah responnya cepat atau lambat, apakah terdapat jeda waktu (*dead time / delay* $L$), apakah pembacaan sensor mengandung banyak derau (*noise*), dan memastikan arah polaritas aksi benar (jika output dinaikkan, pembacaan sensor harus ikut naik — *direct acting*).

### Langkah 3: Penalaan Parameter PID Secara Empiris (Pilih Salah Satu Metode)

#### Metode A: Penalaan Manual Terarah (*Heuristic / Trial-and-Error* Sesuai Pedoman Kuliah Slide 25)
Ini adalah metode yang paling intuitif dan sejalan dengan pedoman tabel pengaruh $K_p, K_i, K_d$ dari perkuliahan Dr. Imam Sapuan:
1. **Nol-kan semua parameter** terlebih dahulu ($K_p = 0, K_i = 0, K_d = 0$).
2. **Atur Proporsional ($K_p$) terlebih dahulu:**
   * Naikkan $K_p$ perlahan sambil memberi perintah target (misal menuju `1500 RPM`).
   * Amati grafik sensor: naikkan hingga respon cukup gesit dan mulai menunjukkan sedikit osilasi/overshoot ringan, lalu turunkan sedikit (~50–70% dari nilai saat mulai berosilasi keras) atau biarkan di titik yang responsif.
   * *Catatan:* Pada tahap ini, kecepatan pasti masih menyisakan *steady-state error* (misal mentok di `1380 RPM`, apalagi saat diberi beban).
3. **Tambahkan Integral ($K_i$) untuk Menghapus *Error*:**
   * Naikkan $K_i$ secara bertahap dengan langkah kecil.
   * Amati bahwa kecepatan perlahan akan merangkak naik hingga tepat mengunci `1500 RPM` ($e_{ss} = 0$), bahkan ketika beban bertambah.
   * *Peringatan:* Jika $K_i$ terlalu besar, respon akan berayun lambat dan mengalami *overshoot* tinggi.
4. **Tambahkan Derivatif ($K_d$) sebagai Peredam:**
   * Naikkan $K_d$ sedikit demi sedikit untuk menahan laju kenaikan yang terlalu agresif dan meredam *overshoot* agar kurva mulus mendekati `1500 RPM`.
   * *Peringatan:* Karena sensor encoder/tachometer memiliki *noise* cuplikan, $K_d$ yang terlalu besar akan membuat motor bergetar/kasar. Terapkan filter penghalus (*Low-Pass Filter*) pada pembacaan kecepatan jika diperlukan.

#### Metode B: Ziegler-Nichols Tipe 1 (*Open-Loop Process Reaction Curve*)
Digunakan jika sistem aman diuji dengan sinyal tangga (*step*) di mode terbuka (*open-loop*) dan menghasilkan grafik berbentuk huruf **S**:
1. Berikan perubahan *step* input sebesar $\Delta u$ pada sistem terbuka, lalu rekam kurva keluaran sensor $y(t)$.
2. Tarik garis singgung pada titik belok kurva yang paling curam.
3. Ukur dua parameter grafik secara langsung tanpa persamaan Laplace:
   * $L$ = waktu tunda semu (*apparent dead time*), yaitu perpotongan garis singgung dengan garis dasar awal.
   * $T$ = konstanta waktu semu, atau kemiringan maksimum $R = \Delta y / T$.
4. Hitung konstanta PID menggunakan tabel empiris Ziegler-Nichols Kurva Reaksi:
   * **P:** $K_p = \frac{T}{K \cdot L}$
   * **PI:** $K_p = 0{,}9 \frac{T}{K \cdot L}$, $\quad T_i = \frac{L}{0{,}3}$
   * **PID:** $K_p = 1{,}2 \frac{T}{K \cdot L}$, $\quad T_i = 2L$, $\quad T_d = 0{,}5L$ (dengan $K = \frac{\Delta y}{\Delta u}$).

#### Metode C: Ziegler-Nichols Tipe 2 (*Closed-Loop Ultimate Gain* — Osilasi Eksperimental)
Digunakan langsung di mode tertutup (*closed-loop*) tanpa harus tahu model fungsi alih:
1. Matikan aksi Integral dan Derivatif ($K_i = 0, K_d = 0$).
2. Naikkan $K_p$ perlahan pada sistem nyata hingga keluaran sensor mengalami **osilasi sinusoidal stabil terus-menerus** (amplitudo konstan, tidak membesar dan tidak mengecil).
3. Catat nilai $K_p$ pada kondisi tersebut sebagai **Penguatan Kritis ($K_u$)** dan ukur jarak waktu antar dua puncak osilasi di grafik sensor sebagai **Periode Kritis ($T_u$)**.
4. Hitung parameter PID awal dari data eksperimen tersebut:
   * $K_p = 0{,}6 \, K_u$
   * $T_i = 0{,}5 \, T_u \implies K_i = \frac{K_p}{T_i}$
   * $T_d = 0{,}125 \, T_u \implies K_d = K_p \cdot T_d$
5. Lakukan *fine-tuning* sesuai kebutuhan aplikasi jika lonjakan (*overshoot*) masih dirasa terlalu besar.

### Langkah 4: Implementasi Digital & Pengujian Gangguan (*Disturbance Rejection*)
1. **Diskretisasi ke Mikrokontroler / ECU:**
   Konversi rumus PID kontinu ke bentuk waktu diskrit dengan periode sampling tetap $T_s$ (misalnya setiap $10\text{ ms}$ atau $20\text{ ms}$):
   $$e[k] = r[k] - y[k]$$
   $$I[k] = I[k-1] + K_i \cdot e[k] \cdot T_s$$
   $$D[k] = K_d \cdot \frac{e[k] - e[k-1]}{T_s}$$
   $$u[k] = K_p e[k] + I[k] + D[k]$$
2. **Proteksi Praktis Sistem Nyata:**
   * **Output Clamping (Saturasi):** Membatasi $u[k]$ agar tidak melebihi batas fisik aktuator (misal PWM $0\text{--}255$ atau throttle $0\text{--}100\%$).
   * **Anti-Windup:** Menghentikan penjumlahan suku Integral $I[k]$ saat aktuator sudah mentok di batas $100\%$ (misalnya saat menanjak sangat curam), agar motor tidak melonjak liar ketika jalan kembali datar.
3. **Validasi Kinerja:**
   * Uji **Set-Point Tracking** (perubahan target kecepatan, misal $0 \to 1500\,\text{RPM}$).
   * Uji **Disturbance Rejection** (memberikan beban pengereman/tanjakan mendadak saat putaran sudah stabil di `1500 RPM` dan memastikan PID mampu memulihkan kembali ke `1500 RPM`).

---

## 5. Penjelasan & Contoh Aplikasi: Kecepatan Motor / *Cruise Control* (`1500 RPM`)

### A. Mengapa Proses Ini Sulit Dimodelkan Persamaan Laplace-nya?
Pada kendaraan nyata (*Cruise Control*) maupun sistem motor berbeban dinamis:
* Persamaan dinamika gaya melibatkan massa total kendaraan + penumpang ($m$), torsi mesin non-linear terhadap bukaan *throttle* dan putaran RPM, rasio transmisi gigi, gaya hambat angin ($F_{\text{aero}} = \frac{1}{2}\rho C_d A v^2$), koefisien gesek ban terhadap aspal yang berubah (basah/kering), serta komponen gravitasi saat menanjak/menurun ($mg\sin\theta(t)$).
* Mustahil menuliskan satu fungsi alih Laplace tunggal yang selalu akurat di semua kondisi jalan. Oleh sebab itu, ECU mobil dan *motor controller* industri menggunakan **PID tanpa bergantung pada model Laplace eksak**.

### B. Cara Kerja Komponen P, I, dan D pada Kasus `1500 RPM`
Bayangkan target putaran adalah **`1500 RPM`** diukur oleh ***Rotary Encoder*** dan digerakkan oleh ***Driver Motor / Throttle Gas***:

1. **Kondisi Awal (Start menuju `1500 RPM`) — Peran Dominan $P$:**
   * Saat baru diaktifkan di `1000 RPM`, error $e = 1500 - 1000 = +500\,\text{RPM}$.
   * Suku **Proporsional ($K_p \cdot e$)** langsung memberi sinyal besar ke *driver*/*throttle* agar motor berakselerasi cepat mengejar `1500 RPM`.
2. **Mendekati Target (`1450 -> 1500 RPM`) — Peran Rem $D$:**
   * Karena kecepatan naik sangat cepat, laju error berubah negatif tajam ($\frac{de}{dt} < 0$).
   * Suku **Derivatif ($K_d \frac{de}{dt}$)** menghasilkan nilai koreksi negatif (mengurangi bukaan gas sedikit sebelum menyentuh `1500 RPM`), sehingga putaran tidak bablas melewati `1500 RPM` (*overshoot* kecil/nol).
3. **Menghadapi Gangguan Tanjakan Jalan & Beban Berat — Peran Kunci $I$:**
   * Tiba-tiba kendaraan melewati **tanjakan curam** atau beban bertambah berat. Gaya gravitasi menarik kecepatan turun menjadi `1380 RPM` ($e = +120\,\text{RPM}$).
   * Jika hanya mengandalkan Kontroler **P** (atau PD), motor membutuhkan sisa error agar gas tetap terbuka tambahan untuk menahan tanjakan, sehingga putaran akan **tertahan permanen di bawah target** (misal `1420 RPM`).
   * Di sinilah **Integral ($K_i \int e\,dt$)** bekerja: selama putaran masih di bawah `1500 RPM`, akumulasi integral terus bertambah setiap milidetik, memaksa *throttle*/PWM membuka lebih besar hingga tenaga mesin cukup untuk menaklukkan tanjakan dan mengembalikan kecepatan tepat ke **`1500 RPM`** ($e_{ss} = 0$).
4. **Ketika Tanjakan Selesai (Masuk Jalan Datar/Turunan):**
   * Tanpa beban tanjakan, putaran sesaat akan naik melewati `1500 RPM` ($e < 0$). Suku D meredam kenaikan cepat dan suku I perlahan menurunkan kembali bukaan *throttle* ke level jalan datar sehingga kembali tenang di **`1500 RPM`**.

### C. Ilustrasi Implementasi Algoritma Mikrokontroler (Contoh Aplikasi Nyata)

```cpp
// Contoh Implementasi PID Tanpa Transfer Function untuk Cruise Control / Motor (Target 1500 RPM)
const float SETPOINT_RPM = 1500.0;
float Kp = 0.45, Ki = 0.25, Kd = 0.05; // Diperoleh dari tuning eksperimental (Trial & Error / Z-N)
float Ts = 0.02;                       // Sampling period 20 ms (50 Hz)

float integral_term = 0.0;
float prev_rpm      = 0.0;

void control_loop() {
    // 1. Baca kecepatan aktual dari Rotary Encoder / Tachometer
    float current_rpm = read_encoder_rpm();

    // 2. Hitung error saat ini
    float error = SETPOINT_RPM - current_rpm;

    // 3. Komponen Proporsional
    float P = Kp * error;

    // 4. Komponen Derivatif (menggunakan derivative-on-measurement agar aman dari lonjakan setpoint)
    float d_rpm = (current_rpm - prev_rpm) / Ts;
    float D = -Kd * d_rpm;

    // 5. Hitung output sementara & cek saturasi untuk Anti-Windup (PWM 0 - 255 / Throttle 0 - 100%)
    float candidate_integral = integral_term + (Ki * error * Ts);
    float u_raw = P + candidate_integral + D;

    if (u_raw >= 0.0 && u_raw <= 255.0) {
        integral_term = candidate_integral; // Akumulasi I hanya jika aktuator tidak jenuh
    }

    float pwm_out = constrain(P + integral_term + D, 0.0, 255.0);

    // 6. Kirim ke Driver Motor / Throttle Gas
    set_motor_driver_pwm(pwm_out);
    prev_rpm = current_rpm;
}
```

---

## 6. Rencana Eksplorasi Media & Persiapan Presentasi (Minggu Ini)

Sesuai arahan bahwa penugasan boleh dieksplorasi dengan media apa saja dan dijadwalkan presentasi minggu ini, berikut rencana paket media yang dapat disiapkan kelompok:

1. **Media Visual / Slide Presentasi Interaktif:**
   * Slide ringkas dan visual menjelaskan:
     1. Masalah nyata (*mengapa fungsi transfer Laplace tidak selalu tersedia di lapangan*).
     2. Konsep *Black-Box PID* dan alur 4 langkah penggunaannya (termasuk perbandingan metode *Trial & Error* vs *Ziegler-Nichols Empiris*).
     3. Studi kasus aplikasi kelompok: **Kecepatan Motor / *Cruise Control* (`1500 RPM`)** lengkap dengan diagram blok (*Encoder $\to$ PID $\to$ Driver/Throttle $\to$ Gangguan Tanjakan/Beban*).
     4. Demo langsung simulasi dan penjelasan kode implementasi.
2. **Media Simulasi Interaktif (Web / Python):**
   * Membuat simulator interaktif (mirip gaya simulator *Massless Cart* pada tugas UTS) khusus untuk **Cruise Control / Kecepatan Motor `1500 RPM`**:
     * Pengguna dapat menggeser *slider* $K_p, K_i, K_d$ tanpa harus memasukkan persamaan Laplace.
     * Tersedia tombol uji **Gangguan Tanjakan / Beban Berat / Gesekan** secara *real-time* untuk membuktikan di hadapan dosen bagaimana aksi P, I, dan D menjaga putaran tetap stabil di `1500 RPM`.
     * Menampilkan animasi motor/mobil serta grafik respon RPM dan bukaan *throttle* (termasuk demonstrasi efek *tuning* manual atau osilasi Z-N secara langsung).
3. **Pembagian Kerja & Jadwal Minggu Ini:**
   * **Hari 1–2:** Finalisasi materi konsep langkah-langkah *model-free PID*, skrip/simulasi interaktif *Cruise Control*, dan uji skenario gangguan (tanjakan, beban, gesekan).
   * **Hari 3:** Penyusunan slide presentasi dan gladi resik penyampaian tim.
   * **Hari 4–5:** Konfirmasi jadwal kelonggaran kelompok untuk presentasi di minggu ini.

### Saran Pembagian Bagian Materi & Presentasi (7 Anggota)
Agar seluruh anggota memiliki porsi pemahaman dan penyampaian yang merata saat presentasi minggu ini, pembagian topik bahasan dapat diatur sebagai berikut (bersifat opsional/dapat disesuaikan kesepakatan tim):

| Bagian Presentasi | Fokus Bahasan |
| :--- | :--- |
| **1. Pembuka & Latar Belakang** | Mengapa di dunia nyata fungsi transfer Laplace $G(s)$ sering tidak diketahui (non-linearitas & gangguan *time-varying*), serta konsep dasar *Black-Box PID*. |
| **2. Identifikasi Arsitektur *Cruise Control*** | Penjelasan komponen sistem Topik 3: Target `1500 RPM`, *Rotary Encoder/Tachometer*, *Driver Motor/Throttle Gas*, serta gangguan tanjakan/gesekan/beban. |
| **3. Langkah 1–2 Operasional (*Open-Loop Check*)** | Pemetaan sinyal $r(t), e(t), u(t), y(t)$ dan uji respon terbuka awal untuk memeriksa polaritas, jeda waktu (*delay*), dan derau sensor. |
| **4. Langkah 3A (*Tuning Trial & Error*)** | Metode penalaan manual terarah ($K_p \to K_i \to K_d$) mengikuti pedoman efek parameter PID tanpa harus tahu persamaan Laplace. |
| **5. Langkah 3B–C (*Ziegler-Nichols Empiris*)** | Konsep penalaan eksperimental *Open-Loop Reaction Curve* ($L, T$) dan *Closed-Loop Ultimate Gain* ($K_u, T_u$). |
| **6. Langkah 4 & Implementasi Digital** | Diskretisasi PID ke mikrokontroler ($T_s$), proteksi saturasi, *anti-windup*, dan peran spesifik P, I, D saat menghadapi tanjakan pada `1500 RPM`. |
| **7. Demo Simulasi & Kesimpulan** | Demonstrasi langsung grafik respon kecepatan motor/`1500 RPM` saat diberi gangguan tanjakan/beban serta rangkuman kesimpulan. |

# Referensi Teknis: Kontrol PID Tanpa Fungsi Transfer (*Model-Free*) & Komponen *Cruise Control*

**Dokumen Fase 1 — Proyek UAS Sistem Pengaturan I (FIE 308)**  
**Topik Kelompok (No. 3):** Kecepatan Motor / *Cruise Control* (`1500 RPM`)

---

## 1. Sumber Pustaka Utama & Keselarasan Materi Kuliah

1. **Katsuhiko Ogata**, *Modern Control Engineering* (4th/5th Ed., Prentice Hall) — Bab 8/10 (*PID Controllers & Ziegler-Nichols Tuning Rules*).
2. **Norman S. Nise**, *Control Systems Engineering* (6th/7th Ed., John Wiley & Sons) — Karakteristik respon transien, kesalahan keadaan tunak, dan penalaan empiris.
3. **Karl J. Åström & Richard M. Murray**, *Feedback Systems: An Introduction for Scientists and Engineers* (Princeton University Press) — Bab 11 (*PID Control*, *Integrator Windup*, *Derivative Filtering*, dan studi kasus *Cruise Control*).
4. **Dr. Imam Sapuan, M.Si.**, *Slide Perkuliahan PID Controller 2026* ([03_pid_controller_slide_kuliah_2026.pdf](file:///home/azzam/Documents/sistem/01_materi/02_materi_uas/03_pid_controller_slide_kuliah_2026.pdf)) — Khususnya Tabel Pedoman Tuning Slide 25 dan prinsip diskretisasi mikrokontroler.

---

## 2. Dasar Teori *Model-Free PID* (Domain Waktu & Diskrit)

Pada proses yang tidak diketahui fungsi transfer Laplace $G(s)$-nya, kontroler beroperasi murni menggunakan galat (*error*) terukur terhadap waktu:
$$e(t) = r(t) - y(t)$$

### A. Bentuk Kontinu (Konseptual)
$$u(t) = K_p \, e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}$$
Atau dalam bentuk standar (*ideal/ISA form*) dengan waktu integral $T_i$ dan waktu derivatif $T_d$:
$$u(t) = K_p \left[ e(t) + \frac{1}{T_i}\int_0^t e(\tau)\,d\tau + T_d \frac{de(t)}{dt} \right]$$
dengan hubungan konversi:
$$K_i = \frac{K_p}{T_i}, \qquad K_d = K_p \cdot T_d$$

### B. Bentuk Diskrit (Implementasi Mikrokontroler / ECU)
Dengan periode pencuplikan tetap $T_s$ (misalnya $T_s = 0{,}02\,\text{s} = 20\,\text{ms}$, frekuensi $50\,\text{Hz}$):
$$e[k] = r[k] - y[k]$$
$$P[k] = K_p \, e[k]$$
$$I[k] = I[k-1] + K_i \, e[k] \, T_s \quad \text{(dengan proteksi Anti-Windup)}$$
$$D[k] = -K_d \, \frac{y_f[k] - y_f[k-1]}{T_s} \quad \text{(Derivative-on-Measurement + Low-Pass Filter)}$$
$$u[k] = \text{clip}\!\left(P[k] + I[k] + D[k],\; u_{\min},\; u_{\max}\right)$$

> **Catatan Teknis Penting untuk Presentasi:**
> 1. **Derivative-on-Measurement ($-K_d \dot{y}$):** Menghitung turunan dari keluaran sensor $y$ (bukan dari error $e$) agar saat *Set Point* diubah mendadak (misal $0 \to 1500\,\text{RPM}$), tidak terjadi lonjakan tajam (*derivative kick*) pada aktuator.
> 2. **Low-Pass Filter pada Sinyal Sensor ($y_f$):** Menggunakan filter eksponensial sederhana $y_f[k] = \alpha \, y[k] + (1-\alpha)\, y_f[k-1]$ untuk meredam *noise* pulsa encoder sebelum masuk ke suku D.
> 3. **Conditional Integration (*Anti-Windup*):** Menghentikan penambahan $I[k]$ apabila sinyal kendali $u[k]$ sudah mentok pada batas aktuator ($0\%$ atau $100\%$) dan error masih mendorong ke arah kejenuhan yang sama.

---

## 3. Rangkuman 3 Metode Penalaan Empiris (Tanpa Persamaan Laplace)

### A. Metode 1: *Trial & Error* Terarah (Sesuai Tabel Pedoman Slide 25 Dr. Imam Sapuan)

| Parameter Dinaikkan | *Rise Time* ($t_r$) | *Overshoot* ($M_p$) | *Settling Time* ($t_s$) | *Steady-State Error* ($e_{ss}$) | Risiko Jika Terlalu Besar |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **$K_p \uparrow$** | Menurun (lebih cepat) | Meningkat | Perubahan kecil | Menurun (tidak pernah nol) | Sistem berosilasi tak stabil |
| **$K_i \uparrow$** | Menurun (lebih cepat) | Meningkat | Meningkat (lebih lama) | **Hilang ($e_{ss} \to 0$)** | Ayunan lambat & *windup* |
| **$K_d \uparrow$** | Perubahan kecil | **Menurun (meredam)** | **Menurun (cepat stabil)** | Tidak berpengaruh | Memperkuat *noise* sensor encoder |

**Urutan Praktis di Lapangan:**
1. Mulai dari $K_p = 0, K_i = 0, K_d = 0$.
2. Naikkan $K_p$ hingga respon cukup cepat (error mengecil meski belum nol).
3. Naikkan $K_i$ perlahan hingga error tunak lenyap di `1500 RPM` (termasuk saat ada beban/tanjakan).
4. Naikkan $K_d$ secukupnya untuk meredam *overshoot* tanpa membuat aktuator bergetar akibat *noise*.

---

### B. Metode 2: *Ziegler-Nichols* Tipe 1 (*Open-Loop Process Reaction Curve*)
Berlaku untuk proses stabil yang menghasilkan **kurva respon berbentuk S** saat diberi masukan tangga (*step*) $\Delta u$ pada mode terbuka (*open-loop*).

Dari garis singgung pada titik belok tercuram kurva respon sensor $y(t)$, diukur secara grafis:
* **$L$** (*apparent dead time / delay time*): waktu tunda semu dari $t=0$ hingga garis singgung memotong garis dasar awal.
* **$T$** (*apparent time constant*): selang waktu dari perpotongan garis singgung di dasar hingga mencapai nilai akhir baru $y_{\infty}$.
* **$K = \dfrac{\Delta y}{\Delta u}$**: penguatan statis proses (*process gain*), yaitu perbandingan perubahan keluaran tunak terhadap besar perubahan input *step*.

| Tipe Kontroler | $K_p$ | $T_i$ | $T_d$ | Konversi $K_i = K_p / T_i$ | Konversi $K_d = K_p \cdot T_d$ |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **P** | $\dfrac{T}{K \cdot L}$ | $\infty$ | $0$ | $0$ | $0$ |
| **PI** | $0{,}9 \dfrac{T}{K \cdot L}$ | $\dfrac{L}{0{,}3}$ | $0$ | $\dfrac{K_p}{3{,}33\,L}$ | $0$ |
| **PID** | $1{,}2 \dfrac{T}{K \cdot L}$ | $2 L$ | $0{,}5 L$ | $\dfrac{K_p}{2 L}$ | $K_p \cdot (0{,}5 L)$ |

---

### C. Metode 3: *Ziegler-Nichols* Tipe 2 (*Closed-Loop Ultimate Gain*)
Dilakukan langsung pada sistem tertutup (*closed-loop*) tanpa perlu mengetahui model matematis:
1. Set $K_i = 0$ dan $K_d = 0$.
2. Naikkan $K_p$ bertahap hingga grafik pembacaan sensor (*tachometer*) mengalami **osilasi sinusoidal stabil terus-menerus** (*sustained oscillation*).
3. Catat nilai $K_p$ tersebut sebagai **$K_u$ (*Ultimate Gain*)** dan ukur periode antar dua puncak osilasi sebagai **$T_u$ (*Ultimate Period*)**.

| Tipe Kontroler | $K_p$ | $T_i$ | $T_d$ | Konversi $K_i = K_p / T_i$ | Konversi $K_d = K_p \cdot T_d$ |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **P** | $0{,}50\, K_u$ | $\infty$ | $0$ | $0$ | $0$ |
| **PI** | $0{,}45\, K_u$ | $0{,}83\, T_u$ | $0$ | $\dfrac{K_p}{0{,}83\, T_u}$ | $0$ |
| **PID** | $0{,}60\, K_u$ | $0{,}50\, T_u$ | $0{,}125\, T_u$ | $\dfrac{K_p}{0{,}50\, T_u}$ | $K_p \cdot (0{,}125\, T_u)$ |

> **Catatan *Fine-Tuning*:** Rumus baku Ziegler-Nichols didesain untuk rasio peluruhan seperempat (*quarter-decay ratio*) yang cenderung memiliki *overshoot* cukup besar ($25\text{--}45\%$). Untuk kenyamanan *Cruise Control*, parameter hasil Z-N digunakan sebagai **titik awal**, lalu diturunkan sedikit $K_p$ dan $K_i$-nya serta disesuaikan $K_d$-nya agar bebas hentakan (*overshoot* $< 5\%$).

---

## 4. Karakteristik Fisis Komponen Topik #3 (*Cruise Control* / Motor `1500 RPM`)

### A. Sensor: *Rotary Encoder* / *Tachometer*
* **Prinsip Kerja:** Piringan bercelah optik atau magnetik yang berputar bersama poros motor menghasilkan pulsa digital sejumlah $\text{PPR}$ (*Pulses Per Revolution*) tiap satu putaran penuh.
* **Konversi ke RPM:** Jika selama waktu cuplik $T_s$ (detik) terhitung $\Delta N$ pulsa, maka:
  $$\text{RPM} = \frac{\Delta N}{\text{PPR} \cdot T_s} \times 60$$
* **Karakteristik Lapangan:** Karena $\Delta N$ berupa bilangan bulat (*integer*), selalu muncul galat kuantisasi (*quantization noise*) yang dapat mengganggu aksi derivatif $D$ jika $T_s$ terlalu singkat atau tidak difilter.

### B. Aktuator: *Driver Motor (PWM)* / *Throttle Gas*
* **Prinsip Kerja:** Sinyal kendali $u(t)$ diterjemahkan menjadi persentase bukaan *throttle* ($0\text{--}100\%$) atau *duty cycle* PWM ($0\text{--}255$ pada mikrokontroler 8-bit) yang mengatur daya/torsi motor.
* **Batasan Fisik (*Saturation* & *Dead-Zone*):**
  * Aktuator tidak bisa memberi tenaga lebih dari $100\%$ maupun kurang dari $0\%$ (kecuali ada pengereman aktif).
  * Terdapat jeda respons aktuator (*actuator lag / dead time*) sebelum torsi benar-benar berubah di poros roda/motor.

### C. Gangguan (*Disturbance*) yang Menyebabkan $G(s)$ Tidak Diketahui
Pada kondisi nyata, percepatan motor/kendaraan dipengaruhi gaya-gaya non-linear dan berubah terhadap waktu:
1. **Tanjakan / Turunan Jalan ($\theta(t)$):** Memunculkan beban torsi gravitasi sebanding dengan $m g \sin\theta(t)$ yang berubah drastis mengikuti kontur jalan.
2. **Perubahan Beban Berat ($m(t)$):** Jumlah penumpang/muatan atau torsi beban mekanis poros tidak konstan, mengubah inersia total sistem.
3. **Gesekan & Hambatan Aerodinamika:** Gesekan bantalan/ban berubah terhadap kondisi permukaan dan suhu, sementara hambatan udara bersifat kuadratik ($\propto v^2$, non-linear).

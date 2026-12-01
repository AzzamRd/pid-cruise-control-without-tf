/*
 * ============================================================================
 * IMPLEMENTASI KONTROLER PID TANPA FUNGSI TRANSFER G(s) (MODEL-FREE)
 * Aplikasi : Pengatur Kecepatan Motor / Cruise Control (Target: 1500 RPM)
 * Sensor   : Rotary Encoder (Interrupt-based Pulse Counter)
 * Aktuator : Driver Motor PWM (0 - 255 / 0 - 100%)
 * Proyek   : Tugas UAS Sistem Pengaturan I (FIE 308) - Kelompok Topik 3
 *            Program Studi S1 Fisika, FST Universitas Airlangga
 * ============================================================================
 * Fitur Praktis Lapangan:
 *   1. Murni domain waktu diskrit (tidak butuh persamaan Laplace G(s))
 *   2. Konversi pulsa Rotary Encoder -> RPM (memakai spesifikasi PPR)
 *   3. Low-Pass Filter pada RPM sebelum masuk komponen Derivatif (anti-noise)
 *   4. Derivative-on-Measurement (mencegah sentakan saat Set Point berubah)
 *   5. Conditional Integration Anti-Windup (aman saat tanjakan ekstrem / jenuh)
 * ============================================================================
 */

// --- Konfigurasi Pin Perangkat Keras ---
const int PIN_ENCODER_A = 2;   // Pin interrupt Rotary Encoder Channel A
const int PIN_MOTOR_PWM = 9;   // Pin PWM menuju Driver Motor (L298N / BTS7960)
const int PIN_MOTOR_DIR = 8;   // Pin arah putaran motor

// --- Parameter Sensor & Sampling ---
const float ENCODER_PPR    = 200.0;  // Pulses Per Revolution (sesuai datasheet encoder)
const unsigned long TS_MS  = 20;     // Periode cuplik Ts = 20 ms (50 Hz)
const float TS_SEC         = 0.02;

// --- Parameter Target & Tuning PID Empiris (Tanpa Persamaan Laplace) ---
// Diperoleh dari hasil penalaan empiris (Trial & Error / Fine-Tuned Z-N)
float setpoint_rpm = 1500.0;
float Kp = 0.20;    // % throttle per RPM
float Ki = 0.15;    // % throttle per (RPM * detik)
float Kd = 0.06;    // % throttle * detik per RPM

// --- Parameter Filter & Batas Aktuator ---
const float LPF_ALPHA = 0.25;   // Koefisien Low-Pass Filter (0 < alpha <= 1)
const float U_MIN     = 0.0;    // Bukaan throttle minimum (%)
const float U_MAX     = 100.0;  // Bukaan throttle maksimum (%)

// --- Variabel Memori Kontroler ---
volatile long pulse_count = 0;
unsigned long last_time_ms = 0;
float integral_term = 0.0;
float rpm_filtered  = 0.0;
bool  first_run     = true;

// Interrupt Service Routine (ISR) untuk menghitung pulsa Rotary Encoder
void encoderISR() {
  pulse_count++;
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_MOTOR_PWM, OUTPUT);
  pinMode(PIN_MOTOR_DIR, OUTPUT);
  digitalWrite(PIN_MOTOR_DIR, HIGH); // Arah putaran maju

  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), encoderISR, RISING);
  last_time_ms = millis();

  Serial.println("Time_ms,Setpoint_RPM,Actual_RPM,Throttle_Pct,PWM_8bit");
}

void loop() {
  unsigned long now_ms = millis();

  if (now_ms - last_time_ms >= TS_MS) {
    last_time_ms = now_ms;

    // 1. Baca jumlah pulsa secara atomik lalu reset pencacah
    noInterrupts();
    long delta_pulses = pulse_count;
    pulse_count = 0;
    interrupts();

    // 2. Konversi pulsa Rotary Encoder menjadi RPM aktual
    //    RPM = (delta_N / (PPR * Ts)) * 60
    float current_rpm = ((float)delta_pulses / (ENCODER_PPR * TS_SEC)) * 60.0;

    // 3. Hitung galat (error) saat ini
    float error = setpoint_rpm - current_rpm;

    // 4. Komponen Proporsional (Kondisi Sekarang)
    float p_term = Kp * error;

    // 5. Komponen Derivatif (Low-Pass Filter + Derivative-on-Measurement)
    float d_term = 0.0;
    if (first_run) {
      rpm_filtered = current_rpm;
      first_run = false;
    } else {
      float prev_rpm_f = rpm_filtered;
      rpm_filtered = (LPF_ALPHA * current_rpm) + ((1.0 - LPF_ALPHA) * prev_rpm_f);
      float drpm_dt = (rpm_filtered - prev_rpm_f) / TS_SEC;
      d_term = -Kd * drpm_dt;
    }

    // 6. Komponen Integral + Proteksi Conditional Integration Anti-Windup
    float candidate_integral = integral_term + (Ki * error * TS_SEC);
    float u_unsat = p_term + candidate_integral + d_term;

    bool saturating_high = (u_unsat > U_MAX) && (error > 0.0);
    bool saturating_low  = (u_unsat < U_MIN) && (error < 0.0);

    if (!saturating_high && !saturating_low) {
      integral_term = candidate_integral;
    }

    // 7. Hitung Sinyal Kontrol Total & Clamping ke Batas Aktuator [0%, 100%]
    float throttle_pct = constrain(p_term + integral_term + d_term, U_MIN, U_MAX);

    // 8. Konversi 0-100% menjadi sinyal PWM 8-bit (0-255) ke Driver Motor
    int pwm_out = (int)round((throttle_pct / 100.0) * 255.0);
    analogWrite(PIN_MOTOR_PWM, pwm_out);

    // 9. Kirim telemetri ke Serial Plotter untuk pengamatan tuning empiris
    Serial.print(now_ms);
    Serial.print(",");
    Serial.print(setpoint_rpm, 1);
    Serial.print(",");
    Serial.print(current_rpm, 1);
    Serial.print(",");
    Serial.print(throttle_pct, 1);
    Serial.print(",");
    Serial.println(pwm_out);
  }
}

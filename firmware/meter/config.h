#pragma once
#include <stdint.h>

constexpr int CH = 3;

// ---------- ขา (เซนเซอร์ต้องอยู่บน ADC1 เท่านั้น เพราะ ADC2 ใช้พร้อม WiFi ไม่ได้) ----------
constexpr uint8_t PIN_V[CH]     = {35, 32, 33};   // ZMPT101B 1-3 (ADC1_7, ADC1_4, ADC1_5)
constexpr uint8_t PIN_I[CH]     = {36, 39, 34};   // ACS712   1-3 (ADC1_0, ADC1_3, ADC1_6)
constexpr uint8_t PIN_RELAY[CH] = {18, 19, 21};   // D18, D19, D21
constexpr int     UART_RX = 16;                   // <- CYD IO22
constexpr int     UART_TX = 17;                   // -> CYD IO27

constexpr bool RELAY_ACTIVE_LOW = true;           // โมดูลรีเลย์ทั่วไปเป็น active-low

// ---------- คาลิเบรต ----------
// V_CAL = แรงดันจากมัลติมิเตอร์ / ค่า mV ที่พิมพ์ใน Serial Monitor (ต้องตั้งเองทุกตัว)
constexpr float V_CAL[CH] = {0.60f, 0.60f, 0.60f};

// ACS712: 5A = 185, 20A = 100, 30A = 66 (mV ต่อแอมป์)
constexpr float ACS_MV_PER_A = 66.0f;    // รุ่น 30A
constexpr float DIVIDER      = 20.0f / (10.0f + 20.0f);     // R 10k บน / 20k ล่าง
constexpr float I_TRIM[CH]   = {1.0f, 1.0f, 1.0f};          // ปรับละเอียดเทียบแคลมป์มิเตอร์

constexpr float I_NOISE = 0.15f;    // ต่ำกว่านี้ถือเป็น 0 (สัญญาณรบกวน ADC)

// ---------- ป้องกัน ----------
constexpr float I_LIMIT  = 8.0f;    // แอมป์ต่อช่อง: ต้องไม่เกินพิกัดรีเลย์ สายไฟ และเซนเซอร์
constexpr int   TRIP_WINDOWS  = 3;  // เกินติดกัน 3 รอบ (~0.6 วินาที) แล้วตัด
constexpr float I_WELDED = 0.30f;   // สั่งปิดแล้วยังมีกระแสเกินนี้ = หน้าสัมผัสอาจติดค้าง
constexpr int   WELD_WINDOWS  = 10;

constexpr uint32_t WINDOW_US     = 200000;   // 10 คลื่นที่ 50 Hz / 12 คลื่นที่ 60 Hz
constexpr uint32_t SAVE_EVERY_MS = 300000;   // บันทึก kWh ลงแฟลชทุก 5 นาที

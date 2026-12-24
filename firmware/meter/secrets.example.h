#pragma once
// คัดลอกไฟล์นี้เป็น secrets.h แล้วใส่ค่าจริง (secrets.h ถูกกันไม่ให้ขึ้น GitHub แล้ว)
#define WIFI_SSID   "your-wifi"
#define WIFI_PASS   "your-wifi-password"

// ใช้ broker ส่วนตัวที่มีรหัสผ่านเท่านั้น เช่น HiveMQ Cloud
// เว้น MQTT_HOST ว่างไว้ = ใช้งานเฉพาะจอทัชสกรีน ไม่ออกเน็ต
#define MQTT_HOST   ""
#define MQTT_PORT   8883
#define MQTT_USER   "your-user"
#define MQTT_PASS_  "your-password"
#define MQTT_BASE   "smartplug/home1"   // ต้องตรงกับหน้าเว็บ

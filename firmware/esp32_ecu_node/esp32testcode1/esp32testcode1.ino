#include <DHT.h>

#define DHTPIN   27
#define DHTTYPE  DHT11
#define ECU_RX   16   // Connects to STM32 D8 (PA9)
#define ECU_TX   17   // Connects to STM32 D2 (PA10)

DHT dht(DHTPIN, DHTTYPE);
HardwareSerial ECUBus(2);

uint16_t hb1_counter = 0;

void setup() {
  Serial.begin(115200);
  ECUBus.begin(9600, SERIAL_8N1, ECU_RX, ECU_TX);
  dht.begin();
  delay(500);
  Serial.println("=== Node 1: Sensor ECU Online ===");
}

void loop() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();

  int temp_x10 = 0;
  int hum_int  = 0;
  int fault    = 0;

  if (isnan(t) || isnan(h)) {
    fault = 1;  // DHT11 disconnected or damaged -> triggers PART:DHT11 fault
  } else {
    temp_x10 = (int)(t * 10.0f);
    hum_int  = (int)h;
    if (hum_int > 99) hum_int = 99;
  }

  hb1_counter = (hb1_counter + 1) % 1000;

  // Send structured telemetry frame to STM32 Master ECU
  char frame[40];
  snprintf(frame, sizeof(frame), "$ECU,%d,%d,%d,%03u\n",
           temp_x10, hum_int, fault, hb1_counter);
  ECUBus.print(frame);

  // Mirror clean status on laptop Serial Monitor
  if (fault) {
    Serial.printf("[NODE 1 -> MASTER] HB1:%03u | SENSOR FAULT (DHT11 Open)\n", hb1_counter);
  } else {
    Serial.printf("[NODE 1 -> MASTER] HB1:%03u | T:%.1fC H:%d%% | BUS:OK\n",
                  hb1_counter, t, hum_int);
  }

  delay(1000);
}
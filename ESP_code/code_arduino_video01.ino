#include "SimpleModbusMaster.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <PubSubClient.h>      // MQTT library
#include <ArduinoJson.h>       // JSON serialization

#define connection_error_led 2


#define baud 19200
#define timeout 2000
#define polling 500 // the scan rate

#define retry_count 10 

// used to toggle the receive/transmit pin on the driver
#define TxEnablePin 0 

// //Larkin 3D-3Y register address

// #define LKstart 0x23
// #define LKstop 0x3E

// //Decimal point
// #define LKDPVIADDR 0x23
// #define LKDPPADDR 0x24

// // Phase voltage
// #define LKVAADDR 0x25
// #define LKVBADDR 0x26
// #define LKVCADDR 0x27

// //Line voltage
// #define LKVABADDR 0x28
// #define LKVBCADDR 0x29
// #define LKVCAADDR 0x2A

// //Current
// #define LKIAADDR 0x2B
// #define LKIBADDR 0x2C
// #define LKICADDR 0x2D

// //Active Power
// #define LKAPAADDR 0x2E
// #define LKAPBADDR 0x2F
// #define LKAPCADDR 0x30
// #define LKTAPADDR 0x31

// //Reactive power
// #define LKRPAADDR 0x32
// #define LKRPBADDR 0x33
// #define LKRPCADDR 0x34
// #define LKTRPADDR 0x35

// //PF
// #define LKPFAADDR 0x36
// #define LKPFBADDR 0x37
// #define LKPFCADDR 0x38
// #define LKTPFADDR 0x39

// //Apparent Power
// #define LKAppPAADDR 0x3A
// #define LKAppPBADDR 0x3B
// #define LKAppPCADDR 0x3C
// #define LKTAppPADDR 0x3D

// //Frequency
// #define LKFADDR 0x3E

//Schneider PM5500 register address
#define SIADDR 2999
#define SVADDR 3019
#define SPADDR 3053
#define SPFADDR 3077
#define SFADDR 3109
#define SEADDR 3199

#define SISIZE 20
#define SVSIZE 34
#define SPSIZE 24
#define SPFSIZE 16
#define SFSIZE 2
#define SESIZE 52

const int SchneiderAddr[] = {SIADDR, SVADDR, SPADDR, SPFADDR, SFADDR, SEADDR};
const int SchneiderSize[] = {SISIZE, SVSIZE, SPSIZE, SPFSIZE, SFSIZE, SESIZE};

const char* ssid = "IoT";
const char* password = "";
const uint8_t newMACAddress[] = {0xb6,0x19,0xfc,0x13,0xf0,0xa7};

// MQTT settings
const char* mqtt_server = "10.229.109.250";  // Your InfluxDB server IP
const int mqtt_port = 1884;
const char* mqtt_user = "la";
const char* mqtt_pass = "1234";

// Create WiFi and MQTT client objects
WiFiClient espClient;
PubSubClient mqtt(espClient);

// const int LKsize = LKstop - LKstart + 1;

// const char *labels[] = {
//     "Va", "Vb", "Vc",
//     "Vab", "Vbc", "Vca",
//     "Ia", "Ib", "Ic",
//     "Pa", "Pb", "Pc", "Ps",
//     "Qa", "Qb", "Qc", "Qs",
//     "PFa", "PFb", "PFc", "PFs",
//     "Sa", "Sb", "Sc", "Ss",
//     "F"
// };

const char *Slabels[] = {
    "Ia",           // Current A
    "Ib",           // Current B
    "Ic",           // Current C
    "In",           // Current N
    "Ig",           // Current G
    "Iavg",         // Current Avg
    "Iunbal_a",     // Current Unbalance A
    "Iunbal_b",     // Current Unbalance B
    "Iunbal_c",     // Current Unbalance C
    "Iunbal_worst", // Current Unbalance Worst
    "Vab",          // Voltage A-B
    "Vbc",          // Voltage B-C
    "Vca",          // Voltage C-A
    "Vll_avg",      // Voltage L-L Avg
    "Va",           // Voltage A-N
    "Vb",           // Voltage B-N
    "Vc",           // Voltage C-N
    "blank",        //3034-3035
    "Vln_avg",      // Voltage L-N Avg
    "Vunbal_ab",    // Voltage Unbalance A-B
    "Vunbal_bc",    // Voltage Unbalance B-C
    "Vunbal_ca",    // Voltage Unbalance C-A
    "Vunbal_ll_worst", // Voltage Unbalance L-L Worst
    "Vunbal_a",     // Voltage Unbalance A-N
    "Vunbal_b",     // Voltage Unbalance B-N
    "Vunbal_c",     // Voltage Unbalance C-N
    "Vunbal_ln_worst", // Voltage Unbalance L-N Worst
    "Pa",           // Active Power A
    "Pb",           // Active Power B
    "Pc",           // Active Power C
    "Ps",           // Active Power Total
    "Qa",           // Reactive Power A
    "Qb",           // Reactive Power B
    "Qc",           // Reactive Power C
    "Qs",           // Reactive Power Total
    "Sa",           // Apparent Power A
    "Sb",           // Apparent Power B
    "Sc",           // Apparent Power C
    "Ss",           // Apparent Power Total
    "PFa",          // Power Factor A
    "PFb",          // Power Factor B
    "PFc",          // Power Factor C
    "PFs",          // Power Factor Total
    "DPFa",         // Displacement Power Factor A
    "DPFb",         // Displacement Power Factor B
    "DPFc",         // Displacement Power Factor C
    "DPFs",         // Displacement Power Factor Total
    "F"             // Frequency
};

const char *device[] = {
  "Finish_Goods", "Lab", "Front_Office(2nd Floor)", "Front_Office(1st Floor)", "Production1", "Compressor","Production2", "Production3", "Production4", "Production5"
};

enum
{
  PACKET1,
  PACKET2,
  PACKET3,
  PACKET4,
  PACKET5,
  PACKET6,
  // PACKET7,
  // PACKET8,
  // PACKET9,
  // PACKET10,
  // PACKET11,
  // PACKET12,
  // PACKET13,
  // PACKET14,
  // PACKET15,
  // leave this last entry
  TOTAL_NO_OF_PACKETS
};

// Create an array of Packets for modbus_update()
Packet packets[TOTAL_NO_OF_PACKETS];

packetPointer packet_Pointer[TOTAL_NO_OF_PACKETS];


int id;

unsigned int SData[6][52];

unsigned int LKdata[5][44];

unsigned long timer;

unsigned long lastMqttCheck = 0;
const unsigned long MQTT_CHECK_INTERVAL = 100; // Check MQTT every 100ms
bool dataReady = false;

float f_2uint_float(unsigned int uint1, unsigned int uint2) {    // reconstruct the float from 2 unsigned integers

  union f_2uint {
    float f;
    uint16_t i[2];
  };

  union f_2uint f_number;
  f_number.i[0] = uint1;
  f_number.i[1] = uint2;

  return f_number.f;
}

float calculate_data(uint16_t raw, uint8_t dp)
{
  float multiplier = pow(10, (dp-4));
  float result = raw * multiplier;
  return result;
}

bool sendDeviceData(const char* deviceId, float values[]) {
  
  Serial.println("=== Preparing to send data ===");

  int length = sizeof(values) / sizeof(values[0]);
  
  StaticJsonDocument<1052> doc;
  
  doc["device_id"] = deviceId;
  if(deviceId == "Finish_Goods"){
    int dud = 0;
    for(int i = 0; i < (48); i++) {
      doc[Slabels[i]] = round(values[i] * 1000.0) / 1000.0;
    }
  }else{
    // for(int i = 0; i < (LKsize-2); i++) {
    //   doc[labels[i]] = values[i];
    // }
  }
  
  
  String payload;
  serializeJson(doc, payload);
  
  // Print payload size and conten
  Serial.print("Payload size: ");
  Serial.println(payload.length());
  Serial.print("Payload: ");
  Serial.println(payload);
  
  char topic[50];
  sprintf(topic, "sensor/%s", deviceId);
  Serial.print("Topic: ");
  Serial.println(topic);

  int retries = 3;
  while(!mqtt.connected() && retries > 0) {
    Serial.println("MQTT disconnected, reconnecting...");
    reconnect();
    retries--;
    delay(100);
  }
  
  // Check MQTT connection
  if (!mqtt.connected()) {
    Serial.println("ERROR: MQTT not connected!");
    return false;
  }
  
  // Try to publish
  Serial.println("Publishing...");
  bool result = false;
  for(int attempt = 0; attempt < 3; attempt++) {
    result = mqtt.publish(topic, payload.c_str(), false); // false = not retained
    
    if (result) {
      Serial.println("✓ Publish SUCCESS");
      mqtt.loop(); // Process any pending MQTT messages
      break;
    } else {
      Serial.print("✗ Publish attempt ");
      Serial.print(attempt + 1);
      Serial.println(" FAILED");
      delay(50);
      mqtt.loop();
    }
  }
  
  return result;
}

int bad_read=0;
void schneider_data()
{
  float value[48];
  int k = 0;
  int dud = 0;
  int m = 1;
  for(int i=0; i<5; i++){
    if(i == 2)m=1000;
    else m = 1;
    for(int j=0; j<SchneiderSize[i]/2; j++){
      mqtt.loop();
      value[k] = f_2uint_float(SData[i][2*j+1],SData[i][2*j]) * m;
      if(value[k] < 0.00001){
        dud++;
        if(dud >= 5 && bad_read < 3){
          bad_read++;
          return;
        }
      }
      k += 1;
    }
    modbus_update(packets);
  }
  if(dud < 5) bad_read = 0;
  sendDeviceData(device[0], value);
}

// void all_data(int id)
// {
//   int reg, x;
//   uint16_t raw; 
//   float value[LKsize];

//   uint8_t voltageDP = (LKdata[id-2][LKDPVIADDR - LKstart] >> 8) & 0xFF;
//   uint8_t currentDP = LKdata[id-2][LKDPVIADDR - LKstart] & 0xFF;
//   uint8_t powerDP = (LKdata[id-2][LKDPPADDR - LKstart] >> 8) & 0xFF;

//   x = 0;

//   //Voltage
//   for(reg = LKVAADDR; reg <= LKVCAADDR; reg++){
//     raw = LKdata[id-2][reg - LKstart];
//     value[x] = calculate_data(raw, voltageDP);
//     x++;
//   }
//   mqtt.loop();
//   modbus_update(packets);
//   //Current
//   for(reg = LKIAADDR; reg <= LKICADDR; reg++){
//     raw = LKdata[id-2][reg - LKstart];
//     value[x] = calculate_data(raw, currentDP);
//     x++;
//   }

//   //Power
//   for(reg = LKAPAADDR; reg <= LKTRPADDR; reg++){
//     raw = LKdata[id-2][reg - LKstart];
//     value[x] = calculate_data(raw, powerDP);
//     if(value[x] > 10000000){
//       return;
//     }
//     x++;
//   }

//   //Power factor
//   for(reg = LKPFAADDR; reg <= LKTPFADDR; reg++){
//     raw = LKdata[id-2][reg - LKstart];
//     value[x] = (float)raw / 1000.0f;
//     x++;
//   }

//   //Apparent Power
//   for(reg = LKAppPAADDR; reg <= LKTAppPADDR; reg++){
//     raw = LKdata[id-2][reg - LKstart];
//     value[x] = calculate_data(raw, powerDP);
//     x++;
//   }

//   //Frequency
//   raw = LKdata[id-2][LKFADDR - LKstart];
//   value[x] = raw / 100.0f;

//   sendDeviceData(device[id-1], value);

//   return;
// }

void reconnect() {
  int retry = 0;
  while (!mqtt.connected()) {
    if (WiFi.status() != WL_CONNECTED){
      WiFi.disconnect();
      delay(1000);
      WiFi.begin(ssid, password);
    }
    Serial.print("Connecting to MQTT...");
    
    // Create a unique client ID
    String clientId = "ESP32-" + WiFi.macAddress();
    
    if (mqtt.connect(clientId.c_str(), mqtt_user, mqtt_pass)) {
      Serial.println("connected");
    } else {
      retry++;
      if(retry == 20) ESP.restart();
      Serial.print("failed, rc=");
      Serial.print(mqtt.state());
      Serial.println(" retrying in 3 seconds");

      // Decode error codes
      switch(mqtt.state()) {
        case -4: Serial.println("  Connection timeout"); break;
        case -3: Serial.println("  Connection lost"); break;
        case -2: Serial.println("  Connect failed"); break;
        case -1: Serial.println("  Disconnected"); break;
        case 1: Serial.println("  Bad protocol"); break;
        case 2: Serial.println("  Bad client ID"); break;
        case 3: Serial.println("  Unavailable"); break;
        case 4: Serial.println("  Bad credentials"); break;
        case 5: Serial.println("  Unauthorized"); break;
      }

      delay(2000);
    }
  }
}

void setup()
{
  Serial.begin(115200);
  delay(10);
  
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);

  WiFi.setAutoReconnect(true);
  WiFi.persistent(true);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(WIFI_PS_NONE);         
  esp_wifi_set_mac(WIFI_IF_STA, &newMACAddress[0]);

  WiFi.begin(ssid, password);
  
  unsigned long start = millis();
  int attempt = 0;
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - start > 10000) {
      if(attempt > 10)ESP.restart();
      Serial.println("\nRetry WiFi...");
      WiFi.disconnect();
      WiFi.begin(ssid, password);
      start = millis();
      attempt += 1;
    }
    delay(500);
    Serial.print(".");
  }
  
  Serial.println("");
  Serial.println("WiFi connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  // Setup MQTT
  mqtt.setServer(mqtt_server, mqtt_port);
  mqtt.setKeepAlive(60);  // Increase keepalive to 60 seconds
  mqtt.setSocketTimeout(30);  // Increase socket timeout
  mqtt.setBufferSize(1000); 
  reconnect();


  for(int i = 0; i < TOTAL_NO_OF_PACKETS; i++){
    packet_Pointer[i] = &packets[i];
  }

  for(int i = 0; i < 6; i++){
    packet_Pointer[i]->id = 1;
    packet_Pointer[i]->function = READ_HOLDING_REGISTERS;
    packet_Pointer[i]->address = SchneiderAddr[i];
    packet_Pointer[i]->no_of_registers = SchneiderSize[i];
    packet_Pointer[i]->register_array = SData[i];
  }

  // for(id = 2; id < TOTAL_NO_OF_PACKETS-4; id++){
  //   packet_Pointer[id+4]->id = id;
  //   packet_Pointer[id+4]->function = READ_HOLDING_REGISTERS;
  //   packet_Pointer[id+4]->address = LKstart;
  //   packet_Pointer[id+4]->no_of_registers = LKsize;
  //   packet_Pointer[id+4]->register_array = LKdata[id-2];
  // } 
  
  modbus_configure(baud, timeout, polling, retry_count, TxEnablePin, packets, TOTAL_NO_OF_PACKETS);
  
  pinMode(connection_error_led, OUTPUT);
  timer = millis();
  lastMqttCheck = millis();
}



void loop()
{
  unsigned long currentMillis = millis();
  

  if (currentMillis - lastMqttCheck >= MQTT_CHECK_INTERVAL) {
    if (!mqtt.connected()) {
      digitalWrite(connection_error_led, HIGH);
      Serial.println("MQTT disconnected in loop!");
      reconnect();
    } else {
      digitalWrite(connection_error_led, LOW);
    }
    mqtt.loop();
    lastMqttCheck = currentMillis;
  }

  modbus_update(packets);  

  if(currentMillis -  timer >= 10000){
    Serial.println();
    schneider_data();
    // mqtt.loop();
    // modbus_update(packets);

    // for(int i=2; i<TOTAL_NO_OF_PACKETS-4; i++){
    //   all_data(i);
    //   mqtt.loop();
    //   modbus_update(packets);
    // }
    timer = currentMillis;
  }
}

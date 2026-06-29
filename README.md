# Program-Node-A
#include <painlessMesh.h> //Library komunikasi mesh ESP32
#include <Wire.h> // Library Komunikasi I2C
#include <RTClib.h> // Library RTC DS3231

//Konfigurasi Jaringan
#define MESH_PREFIX         "MeshSkripsi"  //Nama jaringan mesh
#define MESH_PASSWORD       "12345678" // password jaringan mesh
#define MESH_PORT           5555 //Port komunikasi mesh

//parameter pengujian
#define INTERVAL            1000 //Interval pengiriam paket(ms)
#define TOTAL_PACKET        500 // jumlah paket yang diuji
#define TIMEOUT             3000 //timeout ACK (ms)
#define AUTO_RESTART_DELAY  15000 //Waktu restart otomatis setelah pengujian selesai

//Scheduler untuk task mesh
Scheduler userScheduler;
//objek jaringan mesh
painlessMesh mesh;
//objek RTC DS3231
RTC_DS3231 rtc;

//Variabel utama
uint32_t nodeC_ID = 0; //ID Node C
unsigned long sendTime = 0; //Waktu paket dikirim
unsigned long packetID = 0; //Nomor paket 

//Variabel statistik
int receivedPacket = 0; //Jumlah Paket yang berhasil diterima
int lostPacket = 0; //Jumlah paket yang hilang
float totalLatency = 0; //total seluruh paket
unsigned long minLatency = 999999; //latency minimum
unsigned long maxLatency = 0; // latency maksimum
unsigned long latencyLog[TOTAL_PACKET]; //menyimoan seluruh data latency
bool waitingACK = false; //status tunggu ACK
bool testFinished = false; // status pengujian selesai
unsigned long finishedTime = 0; //Waktu selesai pengujian
int sesiKe = 0; //nomor sesi pengujian


//Menampilkan waktu RTC
void printTime() {
  DateTime now = rtc.now();
  Serial.printf("%02d:%02d:%02d | ", now.hour(), now.minute(), now.second());
}
//Reset data pengujian
void resetTest() {
  nodeC_ID = 0;
  packetID = 0;
  receivedPacket = 0;
  lostPacket = 0;
  totalLatency = 0;
  minLatency = 999999;
  maxLatency = 0;
  waitingACK = false;
  testFinished = false;
  sendTime = 0;
  memset(latencyLog, 0, sizeof(latencyLog));

  sesiKe++;
  Serial.println("\n========================================");
  Serial.printf("       SESI %d DIMULAI\n", sesiKe);
  Serial.println("========================================");
  Serial.println("Menunggu Node C...");

  // minta Node C broadcast ulang
  mesh.sendBroadcast("START_BROADCAST");
}
//Menampilkan Hasil pengujian
void showFinalResult() {
  if (receivedPacket == 0) {
    Serial.println("Tidak ada data diterima");
    finishedTime = millis();
    testFinished = true;
    return;
  }

  float avgLatency = totalLatency / receivedPacket;
  float packetLoss = ((float)lostPacket / TOTAL_PACKET) * 100;

  float variance = 0;
  for (int i = 0; i < receivedPacket; i++) {
    variance += pow(latencyLog[i] - avgLatency, 2);
  }
  float stdLatency = sqrt(variance / receivedPacket);
  float cv = (stdLatency / avgLatency) * 100;

  Serial.println("\n========================================");
  Serial.printf("     HASIL PENGUJIAN - SESI %d\n", sesiKe);
  Serial.println("========================================");
  Serial.printf("Node A ID                 : %u\n", mesh.getNodeId());
  Serial.printf("Node C ID Terdeteksi      : %u\n", nodeC_ID);
  Serial.println("----------------------------------------");
  Serial.printf("Total Packet Dikirim      : %d\n",   TOTAL_PACKET);
  Serial.printf("Packet Diterima           : %d\n",   receivedPacket);
  Serial.printf("Packet Hilang             : %d\n",   lostPacket);
  Serial.printf("Packet Loss (%%)          : %.2f\n", packetLoss);
  Serial.println("----------------------------------------");
  Serial.printf("Latency Rata-rata (ms)    : %.2f\n", avgLatency);
  Serial.printf("Latency Minimum (ms)      : %lu\n",  minLatency);
  Serial.printf("Latency Maksimum (ms)     : %lu\n",  maxLatency);
  Serial.printf("Std Deviasi Latency (ms)  : %.2f\n", stdLatency);
  Serial.printf("CV Latency (%%)           : %.2f\n", cv);
  Serial.println("----------------------------------------");
  Serial.println("Node terhubung:");
  SimpleList<uint32_t> nodes = mesh.getNodeList();
  for (auto &&id : nodes) {
    Serial.printf("  - Node ID: %u\n", id);
  }
  Serial.println("========================================");
  Serial.printf("Sesi %d selesai. Mulai ulang dalam 15 detik...\n", sesiKe);
  Serial.println(">>> SCREENSHOT SEKARANG! <<<");
  Serial.println("========================================");

  finishedTime = millis();
  testFinished = true;
}
//Callback saat menerima pesan
void receivedCallback(uint32_t from, String &msg) {
  if (msg == "NODE_C" && nodeC_ID == 0) {
    nodeC_ID = from;
    printTime();
    Serial.printf("Node C ditemukan | ID: %u\n", nodeC_ID);
    mesh.sendSingle(nodeC_ID, "STOP_BROADCAST");
  }

  if (msg == "ACK") {
    unsigned long latency = millis() - sendTime;
    waitingACK = false;

    if (receivedPacket < TOTAL_PACKET) {
      latencyLog[receivedPacket] = latency;
    }

    receivedPacket++;
    totalLatency += latency;
    if (latency < minLatency) minLatency = latency;
    if (latency > maxLatency) maxLatency = latency;

    printTime();
    Serial.printf("Packet %lu | Latency: %lu ms\n", packetID, latency);
  }
}
//mengirim paket ke node c
void sendPacket() {
  if (testFinished) return;
  if (nodeC_ID == 0) return;
  if (waitingACK) return;

  if ((receivedPacket + lostPacket) >= TOTAL_PACKET) {
    showFinalResult();
    return;
  }

  packetID++;
  mesh.sendSingle(nodeC_ID, "DATA_" + String(packetID));
  printTime();
  Serial.printf("Kirim Packet %lu ke Node C\n", packetID);
  sendTime = millis();
  waitingACK = true;
}
// memeriksa timeout ACK
void checkTimeout() {
  if (waitingACK && millis() - sendTime > TIMEOUT) {
    lostPacket++;
    waitingACK = false;
    printTime();
    Serial.printf("Packet %lu Timeout\n", packetID);
  }
}
//inisialisasi sistem
void setup() {
  Serial.begin(115200);
  Wire.begin();
  if (!rtc.begin()) {
    Serial.println("RTC tidak terdeteksi");
  }
  mesh.init(MESH_PREFIX, MESH_PASSWORD, &userScheduler, MESH_PORT);
  mesh.onReceive(&receivedCallback);

  sesiKe = 1;
  Serial.println("\n========================================");
  Serial.printf("       SESI %d DIMULAI\n", sesiKe);
  Serial.println("========================================");
  Serial.printf("Node A siap | ID: %u\n", mesh.getNodeId());
  Serial.println("Menunggu Node C...");
}
//program utama berjalan terus selama ESP32 aktif
void loop() {

  //memperbarui jaringan mesh agar komunikasi antar node tetap berjalan
  mesh.update();

//jika pengujian telah selesai dan waktu tunggu restart telah tercapai
  if (testFinished && millis() - finishedTime > AUTO_RESTART_DELAY) {
  //mereset seluruh variabel untuk memulai sesi pengujian baru
    resetTest();
  }

//menyimoan waktu terakhir pengiriman paket
  static unsigned long lastSend = 0;

  //jika interval pengiriman telah tercapai
  if (millis() - lastSend > INTERVAL) {
    //mengirim paket ke node c
    sendPacket();
    //memperbarui waktu pengiriman terakhir
    lastSend = millis();
  }
//memeriksa apakah terjadi timeout akibat ACK tidak diterima
  checkTimeout();
}

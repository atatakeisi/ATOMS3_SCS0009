#include <Arduino.h>
#include <M5Unified.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>


WebServer server(80);
const char ssid[] = "robot0009";  // SSID
const char pass[] = "password";   // password
const IPAddress ip(192, 168, 55, 27);      //�@IP address
const IPAddress subnet(255, 255, 255, 0);

Preferences preferences;

class Kalman {
public:
  void setAngle(float angle) {
    this->angle = angle;
    this->rate = 0.0f;
  }

  float getAngle(float newAngle, float newRate, float dt) {
    rate = newRate;
    angle = 0.98f * (angle + rate * dt) + 0.02f * newAngle;
    return angle;
  }

  float getRate() {
    return rate;
  }

private:
  float angle = 0.0f;
  float rate = 0.0f;
};

const int SERVO_TX_PIN = 2;  // ATOM S3 Port A G2
unsigned long lastDisplayUpdate = 0;
unsigned long lastSerialUpdate = 0;
unsigned long txCount = 0;
int lastPosition[] = {0, 0, 0, 0, 0, 0, 0, 0};

void get_theta();
void get_gyro_data();
void handleRoot();
void handleL();
void handleR();
void handleJump();
void handleStep();
void handleImu();
void handleStretch();
void handleAd();
void handleBack();
void handleRoll();
void handleInit();
void handleEstop();
void handleSafeBack();
void handleTest();
void handleOffsetPage();
void handleWakeUpAngleM();
void handleWakeUpAngleP();
void handleKpM();
void handleKpP();
void handleKdM();
void handleKdP();
void handlePeriodM();
void handlePeriodP();
void handlexM();
void handlexP();
void handleHeightM();
void handleHeightP();
void handleUpHeightM();
void handleUpHeightP();
void handleStrideM();
void handleStrideP();
const char* modeName();
void drawStatus();
void browser(void *pvParameters);
void scs_moveToPos(byte id, int position);
void servo_write(int ch, float ang);
void fRIK(float x, float z);
void fLIK(float x, float z);
void rRIK(float x, float z);
void rLIK(float x, float z);


//           ID  0   1   2  3   4   5   6   7
int offset[] = {-8, -12, 6, 22, 20, 18, 0, 28}; 

//leg length
float L1 = 50.0, L2 = 65.0;//unit:mm


Kalman kalmanX, kalmanY;
float kalAngleX, kalAngleDotX, kalAngleY, kalAngleDotY;
unsigned long oldTime = 0, loopTime, nowTime;
float dt;
float accX = 0, accY = 0, accZ = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;
float theta_X = 0.0, theta_Y = 0.0;
float theta_Xdot = 0.0, theta_Ydot = 0.0;

float hX, hY, hXpre, hYpre;

int pos = 0;


int Mode;
bool isInitialized = false;
#define L 1
#define R 2
#define ModeImu 3
#define Jump 4
#define Jump2 42
#define Step 5
#define Stretch 6
#define Advance 7
#define Back 8
#define Roll 9
#define Estop 99
#define TestMode 11
const float TILT_LIMIT = 60.0f;
float supplyVoltage = -1.0f;
unsigned long lastVolUpdate = 0;

String modeBtJump = "off";
String modeBtStep = "off";
String modeBtImu = "off";
String modeBtStretch = "off";
String modeBtAd = "off";
String modeBtBack = "off";
String modeBtL = "off";
String modeBtR = "off";
String modeBtRoll = "off";


//�p�����[�^
//-------------------------------------------------
float wakeUpAngle = -1.0;
int period = 80, x = 60, height = 40, upHeight = 10, stride = 12;
float Kp = 0.3, Kd = 0.3;
//-------------------------------------------------


//�����x�Z���T����X���f�[�^�擾 [deg]
void get_theta() {
  M5.Imu.update();
  M5.Imu.getAccel(&accX, &accY, &accZ);
  //�X�Ίp���o �P�ʂ�deg
  theta_X =  atan(accY / -accZ) * 57.29578f;
  theta_Y = -atan(-accX / -accZ) * 57.29578f;

  if(Mode != Jump2){
    if(pos == 1 && accZ < -0.96) pos = 0;
    if(pos == 0 && accZ > 0.96) pos = 1;
  }
}

//Y�� �p���x�擾
void get_gyro_data() {
  M5.Imu.update();
  M5.Imu.getGyro(&gyroX, &gyroY, &gyroZ);
  theta_Xdot = -gyroX;
  theta_Ydot = gyroY;
}


//browser
void handleRoot() {
  Serial.println("[WEB] GET /");
  String temp = "<!DOCTYPE html>\n<html lang=\"ja\">";
  temp += "<head>";
  temp += "<meta charset=\"utf-8\">";
  temp += "<title>robot0009</title>";
  temp += "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">";
  temp += "<style>";
  temp += "body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;margin:0;background:#f7f7f7;color:#111;}";
  temp += ".container{max-width:360px;margin:auto;text-align:center;font-size:1.1rem;padding:12px;}";
  temp += ".column-3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:12px;}";
  temp += ".column-2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px;}";
  temp += "button{width:100%;height:42px;font-weight:bold;border:1px solid #aaa;background:white;border-radius:6px;}";
  temp += "button.on{background:#22c55e;color:white;}";
  temp += "button.dim{opacity:0.35;pointer-events:none;}";
  temp += "button a{display:block;color:inherit;text-decoration:none;line-height:40px;}";
  temp += ".init-btn{width:100%;height:42px;font-weight:bold;border:none;border-radius:6px;background:#3b82f6;color:white;margin-bottom:10px;}";
  temp += ".init-btn.done{background:#22c55e;}";
  temp += ".init-btn a{color:white;text-decoration:none;display:block;line-height:40px;}";
  temp += ".estop{width:100%;height:50px;font-weight:bold;border:none;border-radius:6px;background:#ef4444;color:white;margin-bottom:8px;}";
  temp += ".estop.active{background:#7f1d1d;}";
  temp += ".estop a{color:white;text-decoration:none;display:block;line-height:48px;font-size:1.1rem;}";
  temp += ".sub-btn{height:38px;font-size:0.9rem;border:1px solid #aaa;background:white;border-radius:6px;}";
  temp += ".sub-btn a{display:block;color:#111;text-decoration:none;line-height:36px;}";
  temp += ".warn{background:#fef3c7;border:1px solid #f59e0b;border-radius:8px;padding:8px;margin-bottom:10px;font-size:0.9rem;}";
  temp += ".estop-warn{background:#fee2e2;border:1px solid #ef4444;border-radius:8px;padding:8px;margin-bottom:10px;font-size:0.9rem;}";
  temp += ".pm{display:inline-block;border:1px solid #aaa;width:54px;height:32px;line-height:32px;margin:3px;background:white;text-decoration:none;color:#111;border-radius:6px;}";
  temp += "span{display:inline-block;width:120px;height:32px;line-height:32px;background:white;border:1px solid #ddd;border-radius:6px;}";
  temp += ".vol{display:inline-block;width:160px;height:32px;line-height:32px;background:white;border:1px solid #ddd;border-radius:6px;font-size:0.9rem;}";
  temp += "</style>";
  temp += "</head><body><div class=\"container\">";
  temp += "<h3>robot0009</h3>";

  // Emergency stop - always at top
  if (Mode == Estop) {
    temp += "<button class=\"estop active\"><a href=\"/estop\">緊急停止中 → 再開</a></button>";
    temp += "<div class=\"estop-warn\">緊急停止中。ボタンAまたは「再開」で解除。</div>";
  } else {
    temp += "<button class=\"estop\"><a href=\"/estop\">緊急停止</a></button>";
  }

  // Init button
  String initClass = isInitialized ? "init-btn done" : "init-btn";
  String initLabel = isInitialized ? "初期設定完了 (再実行)" : "初期設定";
  temp += "<button class=\"" + initClass + "\"><a href=\"/init\">" + initLabel + "</a></button>";

  if (!isInitialized) {
    temp += "<div class=\"warn\">初期設定を実行してから操作してください</div>";
  }

  // Sub-page links
  if (isInitialized) {
    temp += "<div class=\"column-2\">";
    temp += "<button class=\"sub-btn\"><a href=\"/test\">サーボテスト</a></button>";
    temp += "<button class=\"sub-btn\"><a href=\"/offset\">オフセット調整</a></button>";
    temp += "</div>";
  }

  temp += "<div class=\"column-3\">";
  if (isInitialized) {
    temp += "<button class=\"" + modeBtImu + "\"><a href=\"/imu\">IMU</a></button>";
    temp += "<button class=\"" + modeBtAd + "\"><a href=\"/ad\">Advance</a></button>";
    temp += "<button class=\"" + modeBtJump + "\"><a href=\"/Jump\">Jump</a></button>";
    temp += "<button class=\"" + modeBtL + "\"><a href=\"/L\">L</a></button>";
    temp += "<button class=\"" + modeBtStep + "\"><a href=\"/step\">Step</a></button>";
    temp += "<button class=\"" + modeBtR + "\"><a href=\"/R\">R</a></button>";
    temp += "<button class=\"" + modeBtStretch + "\"><a href=\"/stretch\">Stretch</a></button>";
    temp += "<button class=\"" + modeBtBack + "\"><a href=\"/back\">Back</a></button>";
    temp += "<button class=\"" + modeBtRoll + "\"><a href=\"/Roll\">Roll</a></button>";
  } else {
    const char* btnNames[] = {"IMU","Advance","Jump","L","Step","R","Stretch","Back","Roll"};
    for (int i = 0; i < 9; i++) {
      temp += "<button class=\"dim\">";
      temp += btnNames[i];
      temp += "</button>";
    }
  }
  temp += "</div>";

  temp += "wakeUpAngle (deg)<br><a class=\"pm\" href=\"/wakeUpAngleM\">-</a><span>" + String(wakeUpAngle) + "</span><a class=\"pm\" href=\"/wakeUpAngleP\">+</a><br>";
  temp += "period (msec)<br><a class=\"pm\" href=\"/periodM\">-</a><span>" + String(period) + "</span><a class=\"pm\" href=\"/periodP\">+</a><br>";
  temp += "x (mm)<br><a class=\"pm\" href=\"/xM\">-</a><span>" + String(x) + "</span><a class=\"pm\" href=\"/xP\">+</a><br>";
  temp += "height (mm)<br><a class=\"pm\" href=\"/heightM\">-</a><span>" + String(height) + "</span><a class=\"pm\" href=\"/heightP\">+</a><br>";
  temp += "upHeight (mm)<br><a class=\"pm\" href=\"/upHeightM\">-</a><span>" + String(upHeight) + "</span><a class=\"pm\" href=\"/upHeightP\">+</a><br>";
  temp += "stride (mm)<br><a class=\"pm\" href=\"/strideM\">-</a><span>" + String(stride) + "</span><a class=\"pm\" href=\"/strideP\">+</a><br>";
  temp += "Kp<br><a class=\"pm\" href=\"/KpM\">-</a><span>" + String(Kp) + "</span><a class=\"pm\" href=\"/KpP\">+</a><br>";
  temp += "Kd<br><a class=\"pm\" href=\"/KdM\">-</a><span>" + String(Kd) + "</span><a class=\"pm\" href=\"/KdP\">+</a><br>";
  String voltStr = (supplyVoltage > 0) ? (String(supplyVoltage, 2) + " V") : "N/A (要外部確認)";
  temp += "voltage<br><span class=\"vol\">" + voltStr + "</span><br>";

  temp += "</div></body></html>";
  server.send(200, "text/html", temp);
}

void handleL() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtL == "off"){
    modeBtL = "on";
    modeBtR = "off";
    modeBtJump = "off";
    modeBtStep = "off";
    modeBtStretch = "off";
    modeBtAd = "off";
    modeBtBack = "off";
    modeBtImu = "off";
    modeBtRoll = "off";

    Mode = L;
  }else{
    modeBtL = "off";

    Mode = 0;
  }
  handleRoot();
}

void handleR() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtR == "off"){
    modeBtL = "off";
    modeBtR = "on";
    modeBtJump = "off";
    modeBtStep = "off";
    modeBtStretch = "off";
    modeBtAd = "off";
    modeBtBack = "off";
    modeBtImu = "off";
    modeBtRoll = "off";

    Mode = R;
  }else{
    modeBtR = "off";

    Mode = 0;
  }
  handleRoot();
}

void handleJump() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtJump == "off" && pos == 0){
    modeBtL = "off";
    modeBtR = "off";
    modeBtJump = "on";
    modeBtStep = "off";
    modeBtStretch = "off";
    modeBtAd = "off";
    modeBtBack = "off";
    modeBtImu = "off";
    modeBtRoll = "off";

    Mode = Jump;
  }else{
    modeBtJump = "off";

    Mode = 0;
  }
  handleRoot();
}

void handleStep() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtStep == "off"){
    modeBtL = "off";
    modeBtR = "off";
    modeBtJump = "off";
    modeBtStep = "on";
    modeBtStretch = "off";
    modeBtAd = "off";
    modeBtBack = "off";
    modeBtImu = "off";
    modeBtRoll = "off";

    Mode = Step;
  }else{
    modeBtStep = "off";

    Mode = 0;
  }
  handleRoot();
}


void handleImu() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtImu == "off"){
    modeBtL = "off";
    modeBtR = "off";
    modeBtJump = "off";
    modeBtStep = "off";
    modeBtStretch = "off";
    modeBtAd = "off";
    modeBtBack = "off";
    modeBtImu = "on";
    modeBtRoll = "off";
    hX = 0; hY = 0; hXpre = 0; hYpre = 0;
    Mode = ModeImu;
  }else{
    modeBtImu = "off";

    Mode = 0;
  }
  handleRoot();
}

void handleStretch() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtStretch == "off"){
    modeBtL = "off";
    modeBtR = "off";
    modeBtJump = "off";
    modeBtStep = "off";
    modeBtStretch = "on";
    modeBtAd = "off";
    modeBtBack = "off";
    modeBtImu = "off";
    modeBtRoll = "off";

    Mode = Stretch;
  }else{
    modeBtStretch = "off";

    Mode = 0;
  }
  handleRoot();
}

void handleAd() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtAd == "off"){
    modeBtL = "off";
    modeBtR = "off";
    modeBtJump = "off";
    modeBtStep = "off";
    modeBtStretch = "off";
    modeBtAd = "on";
    modeBtBack = "off";
    modeBtImu = "off";
    modeBtRoll = "off";

    Mode = Advance;
  }else{
    modeBtAd = "off";

    Mode = 0;
  }
  handleRoot();
}

void handleBack() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtBack == "off"){
    modeBtL = "off";
    modeBtR = "off";
    modeBtJump = "off";
    modeBtStep = "off";
    modeBtStretch = "off";
    modeBtAd = "off";
    modeBtBack = "on";
    modeBtImu = "off";
    modeBtRoll = "off";

    Mode = Back;
  }else{
    modeBtBack = "off";

    Mode = 0;
  }
  handleRoot();
}

void handleRoll() {
  if (!isInitialized) { handleRoot(); return; }
  if(modeBtRoll == "off"){
    modeBtL = "off";
    modeBtR = "off";
    modeBtJump = "off";
    modeBtStep = "off";
    modeBtStretch = "off";
    modeBtAd = "off";
    modeBtBack = "off";
    modeBtImu = "off";
    modeBtRoll = "on";

    Mode = Roll;
  }else{
    modeBtRoll = "off";

    Mode = 0;
  }
  handleRoot();
}


void handleInit() {
  Serial.println("[INIT] Initialization sequence start");
  Mode = 0;
  modeBtJump = modeBtStep = modeBtImu = modeBtStretch = "off";
  modeBtAd = modeBtBack = modeBtL = modeBtR = modeBtRoll = "off";
  for (int i = 0; i < 8; i++) {
    servo_write(i, 0.0f);
  }
  delay(800);
  isInitialized = true;
  preferences.putBool("initialized", true);
  Serial.println("[INIT] Done. All servos centered, isInitialized=true");
  handleRoot();
}

// ---- E-stop ----
void handleEstop() {
  if (Mode != Estop) {
    Mode = Estop;
    modeBtJump = modeBtStep = modeBtImu = modeBtStretch = "off";
    modeBtAd = modeBtBack = modeBtL = modeBtR = modeBtRoll = "off";
    Serial.println("[ESTOP] Triggered via web");
  } else {
    Mode = 0;
    Serial.println("[ESTOP] Resumed via web");
  }
  handleRoot();
}

// ---- Safe back to Standby ----
void handleSafeBack() {
  Mode = 0;
  modeBtJump = modeBtStep = modeBtImu = modeBtStretch = "off";
  modeBtAd = modeBtBack = modeBtL = modeBtR = modeBtRoll = "off";
  handleRoot();
}

// ---- Servo test page ----
void handleTest() {
  if (!isInitialized) { handleRoot(); return; }
  Mode = TestMode;
  String temp = "<!DOCTYPE html>\n<html lang=\"ja\">";
  temp += "<head><meta charset=\"utf-8\"><title>サーボテスト</title>";
  temp += "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">";
  temp += "<style>";
  temp += "body{font-family:-apple-system,sans-serif;margin:0;background:#f7f7f7;color:#111;}";
  temp += ".container{max-width:360px;margin:auto;padding:12px;text-align:center;}";
  temp += ".row{display:flex;align-items:center;justify-content:center;margin-bottom:8px;gap:6px;}";
  temp += ".lbl{width:36px;text-align:right;font-weight:bold;font-size:0.9rem;}";
  temp += ".btn{width:64px;height:36px;font-weight:bold;border:1px solid #aaa;background:white;border-radius:6px;text-decoration:none;color:#111;display:inline-block;line-height:34px;}";
  temp += ".btn.z{background:#3b82f6;color:white;}";
  temp += ".pos{width:60px;height:36px;line-height:34px;font-size:0.8rem;background:#f0f0f0;border:1px solid #ddd;border-radius:6px;}";
  temp += ".back{width:100%;height:44px;background:#6b7280;color:white;border:none;border-radius:6px;font-weight:bold;margin-top:14px;}";
  temp += ".back a{color:white;text-decoration:none;display:block;line-height:42px;}";
  temp += "</style></head><body><div class=\"container\">";
  temp += "<h3>サーボ個別テスト</h3>";
  temp += "<p style=\"font-size:0.8rem;color:#666;margin-bottom:10px;\">1本ずつ動作確認。IKは無効。<br>[-30°] [0°=中央] [+30°]</p>";
  for (int i = 0; i < 8; i++) {
    temp += "<div class=\"row\">";
    temp += "<span class=\"lbl\">ID" + String(i) + "</span>";
    temp += "<a class=\"btn\" href=\"/tm" + String(i) + "\">-30</a>";
    temp += "<a class=\"btn z\" href=\"/tz" + String(i) + "\">0°</a>";
    temp += "<a class=\"btn\" href=\"/tp" + String(i) + "\">+30</a>";
    temp += "<span class=\"pos\">sig:" + String(lastPosition[i]) + "</span>";
    temp += "</div>";
  }
  temp += "<button class=\"back\"><a href=\"/safe_back\">Standbyへ戻る</a></button>";
  temp += "</div></body></html>";
  server.send(200, "text/html", temp);
}

#define MAKE_TEST_HANDLER(ID) \
void handleTm##ID(){ if(!isInitialized){handleRoot();return;} servo_write(ID,-30.0f); handleTest(); } \
void handleTz##ID(){ if(!isInitialized){handleRoot();return;} servo_write(ID, 0.0f); handleTest(); } \
void handleTp##ID(){ if(!isInitialized){handleRoot();return;} servo_write(ID,+30.0f); handleTest(); }

MAKE_TEST_HANDLER(0)
MAKE_TEST_HANDLER(1)
MAKE_TEST_HANDLER(2)
MAKE_TEST_HANDLER(3)
MAKE_TEST_HANDLER(4)
MAKE_TEST_HANDLER(5)
MAKE_TEST_HANDLER(6)
MAKE_TEST_HANDLER(7)

// ---- Offset adjustment page ----
void handleOffsetPage() {
  String temp = "<!DOCTYPE html>\n<html lang=\"ja\">";
  temp += "<head><meta charset=\"utf-8\"><title>オフセット調整</title>";
  temp += "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">";
  temp += "<style>";
  temp += "body{font-family:-apple-system,sans-serif;margin:0;background:#f7f7f7;color:#111;}";
  temp += ".container{max-width:360px;margin:auto;padding:12px;text-align:center;}";
  temp += ".row{display:flex;align-items:center;justify-content:center;margin-bottom:8px;gap:8px;}";
  temp += ".lbl{width:36px;text-align:right;font-weight:bold;font-size:0.9rem;}";
  temp += ".val{width:56px;height:32px;line-height:32px;background:white;border:1px solid #ddd;border-radius:6px;}";
  temp += ".pm{width:46px;height:32px;line-height:30px;border:1px solid #aaa;background:white;border-radius:6px;text-decoration:none;color:#111;display:inline-block;font-weight:bold;}";
  temp += ".back{width:100%;height:44px;background:#6b7280;color:white;border:none;border-radius:6px;font-weight:bold;margin-top:14px;}";
  temp += ".back a{color:white;text-decoration:none;display:block;line-height:42px;}";
  temp += "</style></head><body><div class=\"container\">";
  temp += "<h3>オフセット調整</h3>";
  temp += "<p style=\"font-size:0.8rem;color:#666;margin-bottom:10px;\">IDsetと共通NVSキー。変更は即反映。<br>調整後、サーボはangle=0へ移動。</p>";
  for (int i = 0; i < 8; i++) {
    temp += "<div class=\"row\">";
    temp += "<span class=\"lbl\">ID" + String(i) + "</span>";
    temp += "<a class=\"pm\" href=\"/oi" + String(i) + "m\">-</a>";
    temp += "<span class=\"val\">" + String(offset[i]) + "</span>";
    temp += "<a class=\"pm\" href=\"/oi" + String(i) + "p\">+</a>";
    temp += "</div>";
  }
  temp += "<button class=\"back\"><a href=\"/safe_back\">Standbyへ戻る</a></button>";
  temp += "</div></body></html>";
  server.send(200, "text/html", temp);
}

#define MAKE_OFFSET_HANDLER(ID) \
void handleOi##ID##m(){ if(offset[ID]-20>=-511){offset[ID]-=20;preferences.putInt("offset" #ID,offset[ID]);} if(isInitialized)servo_write(ID,0.0f); handleOffsetPage(); } \
void handleOi##ID##p(){ if(offset[ID]+20<= 511){offset[ID]+=20;preferences.putInt("offset" #ID,offset[ID]);} if(isInitialized)servo_write(ID,0.0f); handleOffsetPage(); }

MAKE_OFFSET_HANDLER(0)
MAKE_OFFSET_HANDLER(1)
MAKE_OFFSET_HANDLER(2)
MAKE_OFFSET_HANDLER(3)
MAKE_OFFSET_HANDLER(4)
MAKE_OFFSET_HANDLER(5)
MAKE_OFFSET_HANDLER(6)
MAKE_OFFSET_HANDLER(7)

void handleWakeUpAngleM() {
  if(wakeUpAngle > -90.0){
    wakeUpAngle -= 0.5;
    preferences.putFloat("wakeUpAngle", wakeUpAngle);
  }
  handleRoot();
}
void handleWakeUpAngleP() {
  if(wakeUpAngle <= 90.0){
    wakeUpAngle += 0.5;
    preferences.putFloat("wakeUpAngle", wakeUpAngle);
  }
  handleRoot();
}



void handleKpM() {
  if(Kp > 0){
    Kp -= 0.1;
    preferences.putFloat("Kp", Kp);
  }
  handleRoot();
}
void handleKpP() {
  if(Kp <= 10){
    Kp += 0.1;
    preferences.putFloat("Kp", Kp);
  }
  handleRoot();
}

void handleKdM() {
  if(Kd > 0){
    Kd -= 0.1;
    preferences.putFloat("Kd", Kd);
  }
  handleRoot();
}
void handleKdP() {
  if(Kd <= 10){
    Kd += 0.1;
    preferences.putFloat("Kd", Kd);
  }
  handleRoot();
}




void handlePeriodM() {
  if(period > 5){
    period -= 5;
    preferences.putInt("period", period);
  }
  handleRoot();
}
void handlePeriodP() {
  if(period <= 3000){
    period += 5;
    preferences.putInt("period", period);
  }
  handleRoot();
}


void handlexM() {
  if(x > -615){
    x -= 5;
    preferences.putInt("x", x);
  }
  handleRoot();
}
void handlexP() {
  if(x < 515){
    x += 5;
    preferences.putInt("x", x);
  }
  handleRoot();
}


void handleHeightM() {
  if(height > -120){
    height -= 5;
    preferences.putInt("height", height);
  }
  handleRoot();
}
void handleHeightP() {
  if(height <= 120){
    height += 5;
    preferences.putInt("height", height);
  }
  handleRoot();
}

void handleUpHeightM() {
  if(upHeight > 0){
    upHeight -= 2;
    preferences.putInt("upHeight", upHeight);
  }
  handleRoot();
}
void handleUpHeightP() {
  if(upHeight <= 500){
    upHeight += 2;
    preferences.putInt("upHeight", upHeight);
  }
  handleRoot();
}

void handleStrideM() {
  if(stride > 0){
    stride -= 2;
    preferences.putInt("stride", stride);
  }
  handleRoot();
}
void handleStrideP() {
  if(stride <= 40){
    stride += 2;
    preferences.putInt("stride", stride);
  }
  handleRoot();
}


const char* modeName() {
  switch (Mode) {
    case L: return "L";
    case R: return "R";
    case ModeImu: return "IMU";
    case Jump: return "Jump";
    case Jump2: return "Jump2";
    case Step: return "Step";
    case Stretch: return "Stretch";
    case Advance: return "Advance";
    case Back: return "Back";
    case Roll:     return "Roll";
    case Estop:    return "E-STOP";
    case TestMode: return "Test";
    default: return isInitialized ? "Standby" : "Setup";
  }
}

void drawStatus() {
  M5.Display.fillScreen(0x0000);
  M5.Display.setTextColor(0xFFFF, 0x0000);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(0, 0);
  M5.Display.println("robot0009");
  M5.Display.print("Mode: ");
  M5.Display.println(modeName());
  M5.Display.print("IP: ");
  M5.Display.println(WiFi.softAPIP());
  M5.Display.print("STA: ");
  M5.Display.println(WiFi.softAPgetStationNum());
  M5.Display.print("TX G");
  M5.Display.print(SERVO_TX_PIN);
  M5.Display.print(": ");
  M5.Display.println(txCount);
  M5.Display.print("X:");
  M5.Display.print(kalAngleX, 1);
  M5.Display.print(" Y:");
  M5.Display.println(kalAngleY, 1);
  if (supplyVoltage > 0) {
    M5.Display.print("Vbat:");
    M5.Display.print(supplyVoltage, 2);
    M5.Display.println("V");
  }
  if (Mode == Estop) {
    M5.Display.setTextColor(0xF800, 0x0000);
    M5.Display.println("!! E-STOP !!");
    M5.Display.setTextColor(0xFFFF, 0x0000);
  }
}

//Core0
void browser(void *pvParameters) {
  for (;;) {
    server.handleClient();
    if (millis() - lastDisplayUpdate > 500) {
      lastDisplayUpdate = millis();
      drawStatus();
    }
    delay(20);
  }
}


void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  M5.begin(cfg);
  Serial.println("[BOOT] robot0009 ATOM S3 starting");
  M5.Display.setRotation(0);
  drawStatus();
  
  Serial1.begin(1000000, SERIAL_8N1, -1, SERVO_TX_PIN);
  Serial.println("[UART] Serial1 baud=1000000 tx=GPIO2(G2)");
  
  if (!M5.Imu.isEnabled()) {
    Serial.println("[IMU] not available");
  } else {
    Serial.println("[IMU] ready");
  }

  get_theta();
  kalmanX.setAngle(theta_X);
  kalmanY.setAngle(theta_Y);

  delay(200); 
  

  //parameter memory
  preferences.begin("parameter", false);

  for (int i = 0; i < 8; i++) {
    offset[i] = preferences.getInt(("offset" + String(i)).c_str(), offset[i]);
    Serial.printf("[NVS] offset ID%d=%d\n", i, offset[i]);
  }

  isInitialized = preferences.getBool("initialized", false);
  Serial.printf("[BOOT] isInitialized=%s\n", isInitialized ? "true (-> Standby)" : "false (-> Setup)");

  wakeUpAngle = preferences.getFloat("wakeUpAngle", wakeUpAngle);

  Kp = preferences.getFloat("Kp", Kp);
  Kd = preferences.getFloat("Kd", Kd);
  
  period = preferences.getInt("period", period);
  x = preferences.getInt("x", x);
  height = preferences.getInt("height", height);
  upHeight = preferences.getInt("upHeight", upHeight);
  stride = preferences.getInt("stride", stride);


  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(ip, ip, subnet);
  WiFi.softAP(ssid, pass);
  delay(100);
  IPAddress myIP = WiFi.softAPIP();
  Serial.print("[WIFI] AP SSID=");
  Serial.println(ssid);
  Serial.print("[WIFI] AP IP=");
  Serial.println(myIP);
  

  server.on("/", handleRoot); 
  
  server.on("/Jump", handleJump);
  server.on("/step", handleStep);
  server.on("/imu", handleImu);
  server.on("/stretch", handleStretch);
  server.on("/ad", handleAd);
  server.on("/back", handleBack);
  server.on("/L", handleL);
  server.on("/R", handleR);
  server.on("/Roll", handleRoll);
  server.on("/init", handleInit);
  server.on("/estop", handleEstop);
  server.on("/safe_back", handleSafeBack);

  server.on("/test", handleTest);
  server.on("/tm0", handleTm0); server.on("/tz0", handleTz0); server.on("/tp0", handleTp0);
  server.on("/tm1", handleTm1); server.on("/tz1", handleTz1); server.on("/tp1", handleTp1);
  server.on("/tm2", handleTm2); server.on("/tz2", handleTz2); server.on("/tp2", handleTp2);
  server.on("/tm3", handleTm3); server.on("/tz3", handleTz3); server.on("/tp3", handleTp3);
  server.on("/tm4", handleTm4); server.on("/tz4", handleTz4); server.on("/tp4", handleTp4);
  server.on("/tm5", handleTm5); server.on("/tz5", handleTz5); server.on("/tp5", handleTp5);
  server.on("/tm6", handleTm6); server.on("/tz6", handleTz6); server.on("/tp6", handleTp6);
  server.on("/tm7", handleTm7); server.on("/tz7", handleTz7); server.on("/tp7", handleTp7);

  server.on("/offset", handleOffsetPage);
  server.on("/oi0m", handleOi0m); server.on("/oi0p", handleOi0p);
  server.on("/oi1m", handleOi1m); server.on("/oi1p", handleOi1p);
  server.on("/oi2m", handleOi2m); server.on("/oi2p", handleOi2p);
  server.on("/oi3m", handleOi3m); server.on("/oi3p", handleOi3p);
  server.on("/oi4m", handleOi4m); server.on("/oi4p", handleOi4p);
  server.on("/oi5m", handleOi5m); server.on("/oi5p", handleOi5p);
  server.on("/oi6m", handleOi6m); server.on("/oi6p", handleOi6p);
  server.on("/oi7m", handleOi7m); server.on("/oi7p", handleOi7p);

  server.on("/wakeUpAngleM", handleWakeUpAngleM);
  server.on("/wakeUpAngleP", handleWakeUpAngleP);

  server.on("/KpM", handleKpM);
  server.on("/KpP", handleKpP);
  server.on("/KdM", handleKdM);
  server.on("/KdP", handleKdP);
  
  server.on("/periodM", handlePeriodM);
  server.on("/periodP", handlePeriodP);
  server.on("/xM", handlexM);
  server.on("/xP", handlexP);
  server.on("/heightM", handleHeightM);
  server.on("/heightP", handleHeightP);
  server.on("/upHeightM", handleUpHeightM);
  server.on("/upHeightP", handleUpHeightP);
  server.on("/strideM", handleStrideM);
  server.on("/strideP", handleStrideP);
  
  server.begin();
  Serial.println("[WEB] server started on port 80");

  //browser task
  xTaskCreatePinnedToCore(
    browser
    ,  "browser"   // A name just for humans
    ,  4096  // This stack size can be checked & adjusted by reading the Stack Highwater
    ,  NULL
    ,  1  // Priority, with 3 (configMAX_PRIORITIES - 1) being the highest, and 0 being the lowest.
    ,  NULL 
    ,  0);
}


void loop() {
  M5.update();

  // Physical button A: E-stop toggle
  if (M5.BtnA.wasPressed()) {
    if (Mode != Estop) {
      Mode = Estop;
      modeBtJump = modeBtStep = modeBtImu = modeBtStretch = "off";
      modeBtAd = modeBtBack = modeBtL = modeBtR = modeBtRoll = "off";
      Serial.println("[BTN] E-Stop triggered");
    } else {
      Mode = 0;
      Serial.println("[BTN] E-Stop resumed");
    }
  }

  nowTime = micros();
  loopTime = nowTime - oldTime;
  oldTime = nowTime;

  dt = (float)loopTime / 1000000.0; //sec

  get_theta();
  get_gyro_data();

  kalAngleX = kalmanX.getAngle(theta_X, theta_Xdot, dt);
  kalAngleY = kalmanY.getAngle(theta_Y, theta_Ydot, dt);
  kalAngleDotX = kalmanX.getRate();
  kalAngleDotY = kalmanY.getRate();

  // Voltage monitoring (every 5s)
  if (millis() - lastVolUpdate > 5000) {
    lastVolUpdate = millis();
    supplyVoltage = M5.Power.getBatteryVoltage();
  }

  // Auto-stop: tilt limit (skip during Jump/Roll intentional tilts)
  bool tiltExempt = (Mode == Jump || Mode == Jump2 || Mode == Roll || Mode == Estop || Mode == TestMode);
  if (isInitialized && !tiltExempt) {
    if (fabsf(kalAngleX) > TILT_LIMIT || fabsf(kalAngleY) > TILT_LIMIT) {
      Mode = Estop;
      modeBtJump = modeBtStep = modeBtImu = modeBtStretch = "off";
      modeBtAd = modeBtBack = modeBtL = modeBtR = modeBtRoll = "off";
      Serial.printf("[SAFETY] Auto-stop: X=%.1f Y=%.1f\n", kalAngleX, kalAngleY);
    }
  }

  if(millis() - lastSerialUpdate > 1000){
    lastSerialUpdate = millis();
    Serial.print("[RUN] mode=");
    Serial.print(modeName());
    Serial.print(" sta=");
    Serial.print(WiFi.softAPgetStationNum());
    Serial.print(" tx=");
    Serial.print(txCount);
    Serial.print(" pos=");
    for(int i=0;i<8;i++){
      Serial.print(i);
      Serial.print(":");
      Serial.print(lastPosition[i]);
      if(i < 7) Serial.print(",");
    }
    Serial.println();
  }

  if(Mode == Jump){ //�W�����v
    fRIK(20, 35);
    fLIK(20, 35);
    rLIK(-25, 95);
    rRIK(-25, 95);
    delay(500);

    fRIK(-35, 100);
    fLIK(-35, 100);
    delay(160);
    
    
    rRIK(107, -42);
    rLIK(107, -42);
    fRIK(-70, 90);
    fLIK(-70, 90);
    delay(100);

    rRIK(80, 30);
    rLIK(80, 30);
    
    Mode = Jump2;

    fRIK(-85, 40);
    fLIK(-85, 40);

  }else if(Mode == Jump2){
    if(kalAngleX < 0.0 && kalAngleX > wakeUpAngle){
      fRIK(60, 40);
      fLIK(60, 40);
      rRIK(60, 40);
      rLIK(60, 40);
      
      Mode = 0;
    }
  }else if(Mode == Stretch){ //���L
    float tim,tt;
    unsigned long time_mSt= millis();

    tim=0;    
    while(tim<period * 8){
      tim=millis()-time_mSt;
      tt=float(tim * 2 * PI / (period * 8));
      fRIK(x, height + upHeight * sin(tt));
      fLIK(x, height + upHeight * sin(tt));
      rLIK(x, height + upHeight * sin(tt));
      rRIK(x, height + upHeight * sin(tt));
    }
  }else if(Mode == Step){ //������
    float tim,tt;
    unsigned long time_mSt= millis();

    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x, height + upHeight * (0.5 * cos(2*tt) - 0.5));
      fLIK(x, height);
      rLIK(x, height + upHeight * (0.5 * cos(2*tt) - 0.5));
      rRIK(x, height);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x, height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      fLIK(x, height);
      rLIK(x, height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      rRIK(x, height);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x, height);
      fLIK(x, height + upHeight * (0.5 * cos(2*tt) - 0.5));
      rLIK(x, height);
      rRIK(x, height + upHeight * (0.5 * cos(2*tt) - 0.5));
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x, height);
      fLIK(x, height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      rLIK(x, height);
      rRIK(x, height + upHeight * (-0.5 * cos(2*tt) - 0.5));
    }
  }else if(Mode == Advance){ //�O�i
    float tim,tt;
    unsigned long time_mSt= millis();

    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x - stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
      fLIK(x + stride * cos(tt), height);
      rLIK(x + stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
      rRIK(x - stride * cos(tt), height);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x + stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      fLIK(x - stride * sin(tt), height);
      rLIK(x - stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      rRIK(x + stride * sin(tt), height);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x + stride * cos(tt), height);
      fLIK(x - stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
      rLIK(x - stride * cos(tt), height);
      rRIK(x + stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x - stride * sin(tt), height);
      fLIK(x + stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      rLIK(x + stride * sin(tt), height);
      rRIK(x - stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
    }
  }else if(Mode == Back){ //��i
    float tim,tt;
    unsigned long time_mSt= millis();

    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x + stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
      fLIK(x - stride * cos(tt), height);
      rLIK(x - stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
      rRIK(x + stride * cos(tt), height);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x - stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      fLIK(x + stride * sin(tt), height);
      rLIK(x + stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      rRIK(x - stride * sin(tt), height);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x - stride * cos(tt), height);
      fLIK(x + stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
      rLIK(x + stride * cos(tt), height);
      rRIK(x - stride * cos(tt), height + upHeight * (0.5 * cos(2*tt) - 0.5));
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(x + stride * sin(tt), height);
      fLIK(x - stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
      rLIK(x - stride * sin(tt), height);
      rRIK(x + stride * sin(tt), height + upHeight * (-0.5 * cos(2*tt) - 0.5));
    }
  }else if(Mode == R){ //R
    float tim,tt;
    unsigned long time_mSt= millis();

    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10, 40 + 10 * (0.5 * cos(2*tt) - 0.5));
      fLIK(10 + 10 * cos(tt), 40);
      rLIK(10 + 10 * cos(tt), 40 + 10 * (0.5 * cos(2*tt) - 0.5));
      rRIK(10, 40);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10, 40 + 10 * (-0.5 * cos(2*tt) - 0.5));
      fLIK(10 - 10 * sin(tt), 40);
      rLIK(10 - 10 * sin(tt), 40 + 10 *(-0.5 * cos(2*tt) - 0.5));
      rRIK(10, 40);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10, 40);
      fLIK(10 - 10 * cos(tt), 40 + 10 * (0.5 * cos(2*tt) - 0.5));
      rLIK(10 - 10 * cos(tt), 40);
      rRIK(10, 40 + 10 * (0.5 * cos(2*tt) - 0.5));
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10, 40);
      fLIK(10 + 10 * sin(tt), 40 + 10 * (-0.5 * cos(2*tt) - 0.5));
      rLIK(10 + 10 * sin(tt), 40);
      rRIK(10, 40 + 10 * (-0.5 * cos(2*tt) - 0.5));
    }
  }else if(Mode == L){ //L
    float tim,tt;
    unsigned long time_mSt= millis();

    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10 - 10 * cos(tt), 40 + 10 * (0.5 * cos(2*tt) - 0.5));
      fLIK(10, 40);
      rLIK(10, 40 + 10 * (0.5 * cos(2*tt) - 0.5));
      rRIK(10 - 10 * cos(tt), 40);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10 + 10 * sin(tt), 40 + 10 * (-0.5 * cos(2*tt) - 0.5));
      fLIK(10, 40);
      rLIK(10, 40 + 10 *(-0.5 * cos(2*tt) - 0.5));
      rRIK(10 + 10 * sin(tt), 40);
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10 + 10 * cos(tt), 40);
      fLIK(10, 40 + 10 * (0.5 * cos(2*tt) - 0.5));
      rLIK(10, 40);
      rRIK(10 + 10 * cos(tt), 40 + 10 * (0.5 * cos(2*tt) - 0.5));
    }

    time_mSt= millis();
    tim=0;    
    while(tim<period){
      tim=millis()-time_mSt;
      tt=float(tim * PI / 2 / period);
      fRIK(10 - 10 * sin(tt), 40);
      fLIK(10, 40 + 10 * (-0.5 * cos(2*tt) - 0.5));
      rLIK(10, 40);
      rRIK(10 - 10 * sin(tt), 40 + 10 * (-0.5 * cos(2*tt) - 0.5));
    }
  }else if(Mode == Roll){ //���]
    fRIK(50, 30);
    fLIK(50, 30);
    rRIK(50, 30);
    rLIK(50, 30);
    delay(500);

    fRIK(10, 45);
    fLIK(10, 45);
    rRIK(0, 80);
    rLIK(0, 80);
    delay(500);

    fRIK(10, 90);
    fLIK(10, 90);  
    delay(150);

    fRIK(70, -50);
    fLIK(70, -50);
    delay(200);
    
    rRIK(70, -50);
    rLIK(70, -50);
    delay(600);
    
    Mode = 0;
  }else if(Mode == ModeImu){
    hX = hXpre + Kp / 100.0 * kalAngleX + Kd / 100.0 * kalAngleDotX;
    hY = hYpre + Kp / 100.0 * kalAngleY + Kd / 100.0 * kalAngleDotY;
    hX = constrain(hX, -20.0f, 20.0f);
    hY = constrain(hY, -20.0f, 20.0f);
    hXpre = hX;
    hYpre = hY;

    if(pos == 1){ //���]��
      hX = -hX; 
      hY = -hY;
    }

    fRIK(x, height - hX + hY);
    fLIK(x, height - hX - hY);
    rRIK(x, height + hX + hY);
    rLIK(x, height + hX - hY);
  }else if(Mode == Estop || Mode == TestMode){
    // E-stop / test: hold last commanded position, no new IK
  }else{ //待機
    if (isInitialized) {
      fRIK(x, height);
      fLIK(x, height);
      rRIK(x, height);
      rLIK(x, height);
    }
  }
}


//�Q�l https://qiita.com/Ninagawa123/items/7b79c5f5117dd1470ac9
void scs_moveToPos(byte id, int position) {
  // �R�}���h�p�P�b�g���쐬
  byte message[13];
  message[0] = 0xFF;  // �w�b�_
  message[1] = 0xFF;  // �w�b�_
  message[2] = id;    // �T�[�{ID
  message[3] = 9;     // �p�P�b�g�f�[�^��
  message[4] = 3;     // �R�}���h�i3�͏������ݖ��߁j
  message[5] = 42;    // ���W�X�^�擪�ԍ�
  message[6] = (position >> 8) & 0xFF; // �ʒu���o�C�g���
  message[7] = position & 0xFF; // �ʒu���o�C�g����
  message[8] = 0x00;  // ���ԏ��o�C�g����
  message[9] = 0x00;  // ���ԏ��o�C�g���
  message[10] = 0x00; // ���x���o�C�g����
  message[11] = 0x00; // ���x���o�C�g���

  // �`�F�b�N�T���̌v�Z
  byte checksum = 0;
  for (int i = 2; i < 12; i++) {
    checksum += message[i];
  }
  message[12] = ~checksum; // �`�F�b�N�T��

  // �R�}���h�p�P�b�g�𑗐M
  for (int i = 0; i < 13; i++) {
    Serial1.write(message[i]);
  }
}


void servo_write(int ch, float ang){
  int sig = 511 + offset[ch] + int((512.0 / 150.0) * ang);
  sig = constrain(sig, 0, 1023);
  lastPosition[ch] = sig;
  txCount++;
  scs_moveToPos(ch, sig);
  //delayMicroseconds(500);
}



//-------------------------------------------
//IK
//-------------------------------------------
void fRIK(float x, float z){
  float phi,ld, th1, th2;

  ld = sqrt(x*x + z*z);
  if (ld < 0.1f) ld = 0.1f;
  phi = atan2(x, z);

  float c1 = constrain((L1*L1 - L2*L2 + ld*ld) / (2*L1*ld), -1.0f, 1.0f);
  float c2 = constrain((ld*ld - L1*L1 - L2*L2) / (2*L1*L2), -1.0f, 1.0f);
  th1 = 90.0 - (phi + acos(c1)) * 180.0 / PI;
  th2 = acos(c2) * 180.0 / PI;

  if(pos == 0){
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -80.0, 120.0);
    servo_write(6, th2);
    servo_write(4, th1);
  }else{
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -120.0, 80.0);
    servo_write(6, -th2);
    servo_write(4, -th1);
  }
}

void fLIK(float x, float z){
  float phi,ld, th1, th2;

  ld = sqrt(x*x + z*z);
  if (ld < 0.1f) ld = 0.1f;
  phi = atan2(x, z);

  float c1 = constrain((L1*L1 - L2*L2 + ld*ld) / (2*L1*ld), -1.0f, 1.0f);
  float c2 = constrain((ld*ld - L1*L1 - L2*L2) / (2*L1*L2), -1.0f, 1.0f);
  th1 = 90.0 - (phi + acos(c1)) * 180.0 / PI;
  th2 = acos(c2) * 180.0 / PI;

  if(pos == 0){
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -80.0, 120.0);
    servo_write(7, -th2);
    servo_write(5, -th1);
  }else{
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -120.0, 80.0);
    servo_write(7, th2);
    servo_write(5, th1);
  }
}

void rRIK(float x, float z){
  float phi,ld, th1, th2;

  ld = sqrt(x*x + z*z);
  if (ld < 0.1f) ld = 0.1f;
  phi = atan2(x, z);

  float c1 = constrain((L1*L1 - L2*L2 + ld*ld) / (2*L1*ld), -1.0f, 1.0f);
  float c2 = constrain((ld*ld - L1*L1 - L2*L2) / (2*L1*L2), -1.0f, 1.0f);
  th1 = 90.0 - (phi + acos(c1)) * 180.0 / PI;
  th2 = acos(c2) * 180.0 / PI;

  if(pos == 0){
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -80.0, 120.0);
    servo_write(3, -th2);
    servo_write(1, -th1);
  }else{
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -120.0, 80.0);
    servo_write(3, th2);
    servo_write(1, th1);
  }
}

void rLIK(float x, float z){
  float phi,ld, th1, th2;

  ld = sqrt(x*x + z*z);
  if (ld < 0.1f) ld = 0.1f;
  phi = atan2(x, z);

  float c1 = constrain((L1*L1 - L2*L2 + ld*ld) / (2*L1*ld), -1.0f, 1.0f);
  float c2 = constrain((ld*ld - L1*L1 - L2*L2) / (2*L1*L2), -1.0f, 1.0f);
  th1 = 90.0 - (phi + acos(c1)) * 180.0 / PI;
  th2 = acos(c2) * 180.0 / PI;

  if(pos == 0){
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -80.0, 120.0);
    servo_write(2, th2);
    servo_write(0, th1);
  }else{
    th2 = constrain(th2, -120.0, 120.0);
    th1 = constrain(th1, -120.0, 80.0);
    servo_write(2, -th2);
    servo_write(0, -th1);
  }
}
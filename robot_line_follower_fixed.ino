/*
 * Robot Line Follower với nhận diện bàn
 * TỐI ƯU CHO CUA GÓC NHỎ (1/4 ĐƯỜNG TRÒN)
 */

#include <Servo.h>
#include <PID_v1.h>
#include <Keypad.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

Servo quay_truc;
Servo nang_duoi; 
Servo tay_kep;

// PID Configuration
uint8_t speed_robot = 180;  // TĂNG TỐC ĐỘ LÊN CHO CUA NHANH HƠN
int8_t check_out = 0;
double Setpoint = 0, Input, Output;
uint8_t flag_zero = 0;

// ======================================================
// PID PARAMETERS TỐI ƯU CHO CUA GÓC NHỎ
// ======================================================
double Kp = 25.0;    // TĂNG Kp ĐỂ PHẢN ỨNG NHANH VỚI GÓC NHỎ
double Ki = 0.03;    // GIẢM Ki XUỐNG ĐỂ TRÁNH QUÁ ĐỘ
double Kd = 15.0;    // GIẢM Kd ĐỂ GIẢM DAO ĐỘNG KHI CUA NHANH

// PID parameters cho cua gấp (góc nhỏ)
double Kp_sharp = 28.0;   // TĂNG NHIỀU HƠN CHO CUA GÓC NHỎ
double Kd_sharp = 12.0;   // GIẢM Kd KHI CUA GẤP

PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

// Error smoothing - GIẢM LỌC ĐỂ PHẢN ỨNG NHANH HƠN
double smoothedError = 0;
double errorAlpha = 0.7;           // GIẢM LỌC ĐỂ NHANH NHẠY
double errorAlphaHigh = 0.8;       // GIẢM LỌC KHI LỖI LỚN
double errorAlphaSharp = 0.6;      // GIẢM LỌC KHI CUA GẤP

// Rate limiting - TĂNG ĐỂ PHẢN ỨNG NHANH
double lastCorrection = 0;
const double maxCorrectionChange = 25.0;        // TĂNG CHO PHẢN HỒI NHANH
const double maxCorrectionChangeSharp = 35.0;   // TĂNG CHO CUA GẤP

// Sharp turn detection - ĐIỀU CHỈNH CHO GÓC NHỎ
double previousError = 0;
double errorDerivative = 0;
bool isSharpTurn = false;
const double sharpTurnThreshold = 2.2;         // TĂNG NGƯỠNG ĐỂ KHÔNG NHẦM LẪN

// ======================================================
// BIẾN MỚI CHO CUA GÓC NHỎ
// ======================================================
// Tốc độ motor tối ưu cho cua góc nhỏ
const int BASE_SPEED = 180;        // TĂNG TỐC ĐỘ LÊN
const int TURN_SPEED_REDUCTION = 30; // GIẢM BỚT LƯỢNG GIẢM TỐC

// Deadzone tối ưu cho cua nhanh
const int DEADZONE_NORMAL = 3;     // GIẢM DEADZONE ĐỂ NHẠY HƠN
const int DEADZONE_SHARP = 1;      // GIẢM DEADZONE KHI CUA GẤP

// Motor smoothing coefficients - GIẢM LỌC ĐỂ NHANH HƠN
float motorSmoothNormal = 0.80;    // GIẢM LỌC ĐỂ PHẢN ỨNG NHANH
float motorSmoothSharp = 0.70;     // GIẢM LỌC KHI CUA GẤP

// Biến cho cua góc nhỏ
bool isTightTurn = false;
const double tightTurnThreshold = 3.8;  // Ngưỡng cho cua góc nhỏ
int tightTurnCounter = 0;
const int TIGHT_TURN_MIN_COUNT = 3;     // Số lần đọc liên tiếp để xác nhận cua góc nhỏ

// SENSOR CONFIGURATION - BỔ SUNG CALIBRATION
// ======================================================

// 1 = Analog sensors, 0 = Digital sensors
#define USE_ANALOG_SENSORS 1

#if USE_ANALOG_SENSORS
  #define Line_0  A0
  #define Line_1  A1
  #define Line_2  A2
  #define Line_3  A3
  #define Line_4  A4
  
  // Biến calibration
  int sensorMin[5] = {1023, 1023, 1023, 1023, 1023};  // Giá trị nhỏ nhất (vạch đen)
  int sensorMax[5] = {0, 0, 0, 0, 0};                 // Giá trị lớn nhất (nền trắng)
  int sensorThreshold[5];                             // Ngưỡng từng cảm biến
  bool isCalibrated = false;                          // Trạng thái calibration
  int defaultThreshold = 500;                         // Ngưỡng mặc định
  
  // Chế độ sensor
  #define SENSOR_MODE_DEFAULT   0  // Dùng ngưỡng cố định
  #define SENSOR_MODE_CALIB     1  // Dùng ngưỡng đã calibration
  int sensorMode = SENSOR_MODE_DEFAULT;
  
  // Debug
  unsigned long lastSensorDebug = 0;
  const unsigned long SENSOR_DEBUG_INTERVAL = 1000;
#else
  #define Line_0  2
  #define Line_1  3
  #define Line_2  4
  #define Line_3  5
  #define Line_4  6
#endif

byte ss0, ss1, ss2, ss3, ss4; 
double error = 0;
int P, I, D, PID_value, previous_error, initial_motor_speed = 150;

//=======================================================
// Servo và Motor Configuration
int step_quay_truc = 0; 
int step_nang_duoi = 0;
int step_nang_tren = 0;

const int relay = 13;
const int motorA1 = 3;    // Pin 6 of L298
const int motorA2 = 5;    // Pin 7 of L298
const int motorB1 = 6;    // Pin 9 of L298
const int motorB2 = 9;    // Pin 10 of L298
const int buzzer = 4;   
const int passiveBuzzer = 22;  // Còi bị động
const int led = 13;    

int i = 0;
int j = 0;
int state_rec;
int vSpeed = 200;   
char state;
int DOF_C = 0;

// System state
int mode_Run = 0;  // 0 = Stop, 1 = Auto run

// Table management
const int MAX_TABLES = 9;
int targetCrossLines[MAX_TABLES];
int tableCount = 0;
int inputNumber = 0;
bool numberConfirmed = false;
int currentTableIndex = 0;

// Cross-line detection
int crossLineCount = 0;
bool isStoppedByCrossLine = false;
bool isWaitingForConfirmation = false;
unsigned long crossLineDetectedTime = 0;
unsigned long crossLineStopTime = 0;
const unsigned long CROSS_LINE_CONFIRM_DELAY = 500;
const unsigned long CROSS_LINE_STOP_DURATION = 5000;
const int CROSS_LINE_THRESHOLD = 3;

// Keypad 4x4 Configuration
const byte ROWS = 4;
const byte COLS = 4;

char keys[ROWS][COLS] = {
    {'1','2','3','A'},
    {'4','5','6','B'},
    {'7','8','9','C'},
    {'*','0','#','D'}
};

byte rowPins[ROWS] = {2, 7, 8, A5};
byte colPins[COLS] = {10, 11, 4, 13};

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

bool keypadEnabled = true;
char keypadState = '\0';

// I2C LCD Configuration (SDA=Pin 20, SCL=Pin 21 on Mega)
LiquidCrystal_I2C lcd(0x27, 16, 2);

unsigned long lastLCDUpdate = 0;
const unsigned long LCD_UPDATE_INTERVAL = 300;

// ======================================================
// HÀM CALIBRATION MỚI - KHÔNG ẢNH HƯỞNG CHỨC NĂNG KHÁC
// ======================================================

#if USE_ANALOG_SENSORS
// Hàm đọc cảm biến với lọc nhiễu
int readSensor(int pin) {
  int total = 0;
  for(int i = 0; i < 3; i++) {
    total += analogRead(pin);
    delayMicroseconds(100);
  }
  return total / 3;
}

// Hàm calibration tự động
void calibrateSensors() {
  Serial.println("=== BAT DAU CALIBRATION ===");
  Serial.println("1. Dat xe tren NEN TRANG cua be mat hien tai");
  Serial.println("   (Nen cua be mat HiFlex/ban map)");
  Serial.println("2. Doi 3 giay...");
  
  // Reset giá trị
  for(int i = 0; i < 5; i++) {
    sensorMax[i] = 0;
  }
  
  delay(3000);
  Serial.println("Dang doc gia tri nen trang...");
  
  // Đọc giá trị nền trắng (lấy giá trị lớn nhất)
  for(int i = 0; i < 50; i++) {
    int val0 = analogRead(Line_0);
    int val1 = analogRead(Line_1);
    int val2 = analogRead(Line_2);
    int val3 = analogRead(Line_3);
    int val4 = analogRead(Line_4);
    
    sensorMax[0] = max(sensorMax[0], val0);
    sensorMax[1] = max(sensorMax[1], val1);
    sensorMax[2] = max(sensorMax[2], val2);
    sensorMax[3] = max(sensorMax[3], val3);
    sensorMax[4] = max(sensorMax[4], val4);
    
    if(i % 10 == 0) Serial.print(".");
    delay(50);
  }
  Serial.println();
  
  Serial.println("3. Dat xe tren VACH DEN cua be mat hien tai");
  Serial.println("   (Vach line den tren be mat)");
  Serial.println("4. Doi 3 giay...");
  
  for(int i = 0; i < 5; i++) {
    sensorMin[i] = 1023;
  }
  
  delay(3000);
  Serial.println("Dang doc gia tri vach den...");
  
  // Đọc giá trị vạch đen (lấy giá trị nhỏ nhất)
  for(int i = 0; i < 50; i++) {
    int val0 = analogRead(Line_0);
    int val1 = analogRead(Line_1);
    int val2 = analogRead(Line_2);
    int val3 = analogRead(Line_3);
    int val4 = analogRead(Line_4);
    
    sensorMin[0] = min(sensorMin[0], val0);
    sensorMin[1] = min(sensorMin[1], val1);
    sensorMin[2] = min(sensorMin[2], val2);
    sensorMin[3] = min(sensorMin[3], val3);
    sensorMin[4] = min(sensorMin[4], val4);
    
    if(i % 10 == 0) Serial.print(".");
    delay(50);
  }
  Serial.println();
  
  // Tính ngưỡng cho từng cảm biến
  for(int i = 0; i < 5; i++) {
    sensorThreshold[i] = (sensorMin[i] + sensorMax[i]) / 2;
  }
  
  // In kết quả calibration
  Serial.println("=== KET QUA CALIBRATION ===");
  Serial.println("Cam bien |  Min |  Max | Nguong");
  Serial.println("---------|------|------|-------");
  for(int i = 0; i < 5; i++) {
    Serial.print("Sensor ");
    Serial.print(i);
    Serial.print(" | ");
    if(sensorMin[i] < 100) Serial.print(" ");
    if(sensorMin[i] < 10) Serial.print(" ");
    Serial.print(sensorMin[i]);
    Serial.print(" | ");
    if(sensorMax[i] < 100) Serial.print(" ");
    if(sensorMax[i] < 10) Serial.print(" ");
    Serial.print(sensorMax[i]);
    Serial.print(" | ");
    if(sensorThreshold[i] < 100) Serial.print(" ");
    if(sensorThreshold[i] < 10) Serial.print(" ");
    Serial.println(sensorThreshold[i]);
  }
  
  Serial.println("==============================");
  if((sensorMax[2] - sensorMin[2]) < 100) {
    Serial.println("CANH BAO: Do chenh lech qua nho (<100)");
    Serial.println("Co the cam bien khong doc tot tren be mat nay");
  } else {
    Serial.println("Calibration thanh cong!");
    isCalibrated = true;
    sensorMode = SENSOR_MODE_CALIB;
  }
}

// Hàm test cảm biến
void sensorTestMode() {
  Serial.println("=== CHE DO TEST CAM BIEN ===");
  Serial.println("Hien thi gia tri analog cua 5 cam bien");
  Serial.println("Nhan phim bat ky de thoat");
  Serial.println("-------------------------------");
  
  keypadEnabled = false;
  
  while(!keypad.getKey() && !Serial.available()) {
    int val0 = readSensor(Line_0);
    int val1 = readSensor(Line_1);
    int val2 = readSensor(Line_2);
    int val3 = readSensor(Line_3);
    int val4 = readSensor(Line_4);
    
    Serial.print("A0:");
    Serial.print(val0);
    if(val0 < 100) Serial.print(" ");
    if(val0 < 10) Serial.print(" ");
    
    Serial.print(" A1:");
    Serial.print(val1);
    if(val1 < 100) Serial.print(" ");
    if(val1 < 10) Serial.print(" ");
    
    Serial.print(" A2:");
    Serial.print(val2);
    if(val2 < 100) Serial.print(" ");
    if(val2 < 10) Serial.print(" ");
    
    Serial.print(" A3:");
    Serial.print(val3);
    if(val3 < 100) Serial.print(" ");
    if(val3 < 10) Serial.print(" ");
    
    Serial.print(" A4:");
    Serial.print(val4);
    if(val4 < 100) Serial.print(" ");
    if(val4 < 10) Serial.print(" ");
    
    // Hiển thị trạng thái
    Serial.print(" | ");
    
    if(sensorMode == SENSOR_MODE_CALIB && isCalibrated) {
      Serial.print(val0 > sensorThreshold[0] ? "1" : "0");
      Serial.print(val1 > sensorThreshold[1] ? "1" : "0");
      Serial.print(val2 > sensorThreshold[2] ? "1" : "0");
      Serial.print(val3 > sensorThreshold[3] ? "1" : "0");
      Serial.print(val4 > sensorThreshold[4] ? "1" : "0");
      Serial.print(" (Calib)");
    } else {
      Serial.print(val0 > defaultThreshold ? "1" : "0");
      Serial.print(val1 > defaultThreshold ? "1" : "0");
      Serial.print(val2 > defaultThreshold ? "1" : "0");
      Serial.print(val3 > defaultThreshold ? "1" : "0");
      Serial.print(val4 > defaultThreshold ? "1" : "0");
      Serial.print(" (Default)");
    }
    
    Serial.println();
    
    delay(500);
  }
  
  // Xóa buffer
  while(Serial.available()) Serial.read();
  
  keypadEnabled = true;
  Serial.println("Thoat che do test");
}

// Hàm chuyển đổi chế độ cảm biến
void toggleSensorMode() {
  if(sensorMode == SENSOR_MODE_DEFAULT) {
    if(isCalibrated) {
      sensorMode = SENSOR_MODE_CALIB;
      Serial.println("Chuyen sang che do CAM BIEN CALIBRATION");
    } else {
      Serial.println("Chua co du lieu calibration!");
      Serial.println("Su dung 'T' de calibration truoc");
    }
  } else {
    sensorMode = SENSOR_MODE_DEFAULT;
    Serial.println("Chuyen sang che do CAM BIEN MAC DINH");
  }
}
#endif

//=======================================================
void setup() {
    // Servo setup
    quay_truc.attach(10);
    nang_duoi.attach(11);
    tay_kep.attach(12);
    
    quay_truc.write(0);
    nang_duoi.write(0);
    tay_kep.write(0);

    // Motor setup
    pinMode(motorA1, OUTPUT);
    pinMode(motorA2, OUTPUT);
    pinMode(motorB1, OUTPUT);
    pinMode(motorB2, OUTPUT);
    pinMode(buzzer, OUTPUT);
    pinMode(passiveBuzzer, OUTPUT);
    
    analogWrite(motorB1, 0);
    analogWrite(motorA1, 0);
    analogWrite(motorA2, 0);
    analogWrite(motorB2, 0);

    // Sensor setup
    #if USE_ANALOG_SENSORS
        // Analog pins
        pinMode(Line_0, INPUT);
        pinMode(Line_1, INPUT);
        pinMode(Line_2, INPUT);
        pinMode(Line_3, INPUT);
        pinMode(Line_4, INPUT);
        
        // Khởi tạo ngưỡng mặc định
        for(int i = 0; i < 5; i++) {
            sensorThreshold[i] = defaultThreshold;
        }
    #else
        pinMode(Line_0, INPUT);
        pinMode(Line_1, INPUT);
        pinMode(Line_2, INPUT);
        pinMode(Line_3, INPUT);
        pinMode(Line_4, INPUT);
    #endif

    // ======================================================
    // PID SETUP TỐI ƯU CHO GÓC NHỎ
    // ======================================================
    myPID.SetSampleTime(8);  // GIẢM XUỐNG 8ms ĐỂ PHẢN ỨNG NHANH
    myPID.SetMode(AUTOMATIC); 
    myPID.SetOutputLimits(-speed_robot, speed_robot);
    
    smoothedError = 0;
    lastCorrection = 0;
    previousError = 0;
    errorDerivative = 0;
    isSharpTurn = false;
    isTightTurn = false;
    tightTurnCounter = 0;
    
    // Đặt lại tốc độ cơ bản
    speed_robot = BASE_SPEED;
    
    tableCount = 0;
    inputNumber = 0;
    numberConfirmed = false;
    currentTableIndex = 0;
    for(int i = 0; i < MAX_TABLES; i++) {
        targetCrossLines[i] = 0;
    }
    
    crossLineCount = 0;
    isStoppedByCrossLine = false;
    isWaitingForConfirmation = false;
    crossLineDetectedTime = 0;
    crossLineStopTime = 0;

    pinMode(led, OUTPUT);
    digitalWrite(led, LOW); 

    // LCD setup
    lcd.init();
    lcd.backlight();
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Robot Cua Nho");
    lcd.setCursor(0, 1);
    lcd.print("PID Fast");
    delay(500);

    // Serial setup
    Serial.begin(9600);
    Serial.println("=== ROBOT LINE FOLLOWER - TỐI ƯU CHO CUA GÓC NHỎ ===");
    Serial.println("✅ ĐÃ TỐI ƯU CHO CUA 1/4 ĐƯỜNG TRÒN");
    Serial.print("✅ PID Parameters: Kp=");
    Serial.print(Kp);
    Serial.print(", Ki=");
    Serial.print(Ki);
    Serial.print(", Kd=");
    Serial.println(Kd);
    Serial.print("✅ Base Speed: ");
    Serial.println(BASE_SPEED);
    Serial.print("✅ Sample Time: ");
    Serial.println("8ms");
    Serial.println("");
    Serial.println("KEYPAD LAYOUT:");
    Serial.println("1 2 3 A");
    Serial.println("4 5 6 B");
    Serial.println("7 8 9 C");
    Serial.println("* 0 # D");
    Serial.println("");
    Serial.println("✅ HUONG DAN SU DUNG CHINH:");
    Serial.println("1. Nhap so ban (1-9) bang keypad");
    Serial.println("2. Nhan A de xac nhan so ban");
    Serial.println("3. Nhan B de bat dau chay");
    Serial.println("4. Xe se dung lai khi phat hien du so ban da nhap");
    Serial.println("");
    Serial.println("🎯 CHỨC NĂNG MỚI - CALIBRATION:");
    Serial.println("T: Bat dau calibration (tren be mat hien tai)");
    Serial.println("S: Test gia tri cam bien");
    Serial.println("M: Chuyen doi che do cam bien (Default/Calib)");
    Serial.println("");
    Serial.println("⚡ PID TỐI ƯU CHO CUA GÓC NHỎ:");
    Serial.println("- Tăng Kp lên 25 để phản ứng nhanh");
    Serial.println("- Tăng tốc độ cơ bản lên 180");
    Serial.println("- Giảm deadzone để nhạy hơn");
    Serial.println("- Tăng rate limit cho cua nhanh");
    Serial.println("");
    Serial.println("CHUC NANG PHIM:");
    Serial.println("1-9: Nhap so ban (1-9)");
    Serial.println("A: Xac nhan so ban da nhap");
    Serial.println("B: Bat dau chay (chi khi da xac nhan so ban)");
    Serial.println("C: Reset/Xoa so ban da nhap");
    Serial.println("D: Dung khan cap");
    Serial.println("T: Calibration cam bien");
    Serial.println("S: Test cam bien");
    Serial.println("M: Doi che do cam bien");
    Serial.println("");
    Serial.println("✅ PHAT HIEN LINE CHAN NGANG:");
    Serial.println("- Khi >= 3 cam bien phat hien line: Se dung sau 1 giay");
    Serial.println("- Xe van chay binh thuong trong 1 giay dau");
    Serial.println("- Sau 1 giay: Xe tu dong dung 5 giay");
    Serial.println("- Dem so ban tang len moi lan dung xe");
    Serial.println("- Xe dung vinh vien khi dat du so ban da nhap");
    
    vSpeed = 255;
    
    Serial.println("");
    Serial.println(">>> VUI LONG NHAP SO BAN TRUOC KHI CHAY!");
    Serial.println(">>> Nhap so ban (1-9) -> Nhan A -> Nhan B de chay");
    Serial.println(">>> Neu xe khong chay duoc tren HIFLEX: Nhan T de calibration!");
}

void loop() {
    handleKeypad();
    
    if(Serial.available()) {
        state = Serial.read();
    }

    char command = (keypadState != '\0') ? keypadState : state;
    keypadState = '\0';

    // Handle input commands
    if (command >= '1' && command <= '9') {
        if(mode_Run == 0) {
            inputNumber = command - '0';
            Serial.print(">>> Nhap so ban: ");
            Serial.println(inputNumber);
            Serial.println(">>> Nhan A de them vao danh sach");
        }
    }
    else if (command == 'A') {
        // Add table to list
        if(mode_Run == 0 && inputNumber > 0 && tableCount < MAX_TABLES) {
            targetCrossLines[tableCount] = inputNumber;
            tableCount++;
            numberConfirmed = true;
            Serial.print(">>> Them ban so ");
            Serial.print(inputNumber);
            Serial.print(" vao danh sach. Tong: ");
            Serial.print(tableCount);
            Serial.print(" ban (");
            for(int i = 0; i < tableCount; i++) {
                Serial.print(targetCrossLines[i]);
                if(i < tableCount - 1) Serial.print(", ");
            }
            Serial.println(")");
            Serial.println(">>> Nhan B de bat dau chay");
            inputNumber = 0;
        }
        else if(mode_Run == 0 && tableCount >= MAX_TABLES) {
            Serial.println(">>> Da nhap toi da so ban!");
        }
    }
    else if (command == 'B') {
        // Start running
        if(mode_Run == 0 && numberConfirmed && tableCount > 0) {
            mode_Run = 1;
            crossLineCount = 0;
            currentTableIndex = 0;
            Serial.print(">>> BAT DAU CHAY! Danh sach ban: ");
            for(int i = 0; i < tableCount; i++) {
                Serial.print(targetCrossLines[i]);
                if(i < tableCount - 1) Serial.print(", ");
            }
            Serial.println();
        }
        else if(mode_Run == 0) {
            Serial.println(">>> Vui long nhap so ban (1-9) va nhan A de them vao danh sach truoc!");
        }
        else {
            // Stop if running
            mode_Run = 0;
            analogWrite(motorA1, 0);
            analogWrite(motorA2, 0);
            analogWrite(motorB1, 0);
            analogWrite(motorB2, 0);
            Serial.println("Mode: DUNG");
            keypadEnabled = true;
        }
    }
    else if (command == 'D') {
        // Emergency stop
        mode_Run = 0;
        analogWrite(motorA1, 0);
        analogWrite(motorA2, 0);
        analogWrite(motorB1, 0);
        analogWrite(motorB2, 0);
        Serial.println(">>> DUNG KHAN CAP!");
        keypadEnabled = true;
    }
    else if (command == 'C') {
        // Reset system
        mode_Run = 0;
        analogWrite(motorA1, 0);
        analogWrite(motorA2, 0);
        analogWrite(motorB1, 0);
        analogWrite(motorB2, 0);
        inputNumber = 0;
        tableCount = 0;
        for(int i = 0; i < MAX_TABLES; i++) {
            targetCrossLines[i] = 0;
        }
        numberConfirmed = false;
        crossLineCount = 0;
        currentTableIndex = 0;
        isStoppedByCrossLine = false;
        isWaitingForConfirmation = false;
        crossLineDetectedTime = 0;
        smoothedError = 0;
        error = 0;
        Serial.println(">>> RESET HE THONG - Xoa danh sach ban");
        keypadEnabled = true;
    }
    // ======================================================
    // CÁC LỆNH MỚI CHO CALIBRATION
    // ======================================================
    #if USE_ANALOG_SENSORS
    else if (command == 'T' || command == 't') {
        // Calibration sensors
        if(mode_Run == 0) {
            calibrateSensors();
        } else {
            Serial.println(">>> Vui long DUNG xe truoc khi calibration!");
        }
    }
    else if (command == 'S' || command == 's') {
        // Test sensor values
        if(mode_Run == 0) {
            sensorTestMode();
        } else {
            Serial.println(">>> Vui long DUNG xe truoc khi test cam bien!");
        }
    }
    else if (command == 'M' || command == 'm') {
        // Toggle sensor mode
        if(mode_Run == 0) {
            toggleSensorMode();
        } else {
            Serial.println(">>> Vui long DUNG xe truoc khi doi che do cam bien!");
        }
    }
    #endif
    // ======================================================
    else if (command == 'U') {
        // Serial command: Start (if table list exists)
        if(tableCount > 0) {
            mode_Run = 1;
            crossLineCount = 0;
            currentTableIndex = 0;
            Serial.println("Mode: CHAY TU DONG (từ Serial)");
        }
    }

    if(mode_Run == 0) {
        handleManualControl();
    }
    else if(mode_Run == 1) {
        Setpoint = 0;  
        do_line();
        
        unsigned long currentTime = millis();
        
        // Check if all tables reached
        if(allTablesReached()) {
            mode_Run = 0;
            analogWrite(motorA1, 0);
            analogWrite(motorA2, 0);
            analogWrite(motorB1, 0);
            analogWrite(motorB2, 0);
            Serial.println(">>> HOAN THANH! Da den tat ca cac ban!");
            Serial.print(">>> Danh sach ban: ");
            for(int i = 0; i < tableCount; i++) {
                Serial.print(targetCrossLines[i]);
                if(i < tableCount - 1) Serial.print(", ");
            }
            Serial.println();
            Serial.println(">>> Xe da dung lai!");
            clearTableList();
            return;
        }
        
        if(isStoppedByCrossLine) {
            // Currently stopped at table
            if(currentTime - crossLineStopTime >= CROSS_LINE_STOP_DURATION) {
                isStoppedByCrossLine = false;
                isWaitingForConfirmation = false;
                
                if(allTablesReached()) {
                    mode_Run = 0;
                    analogWrite(motorA1, 0);
                    analogWrite(motorA2, 0);
                    analogWrite(motorB1, 0);
                    analogWrite(motorB2, 0);
                    Serial.println(">>> HOAN THANH! Da den tat ca cac ban!");
                    Serial.print(">>> Danh sach ban: ");
                    for(int i = 0; i < tableCount; i++) {
                        Serial.print(targetCrossLines[i]);
                        if(i < tableCount - 1) Serial.print(", ");
                    }
                    Serial.println();
                    clearTableList();
                    return;
                }
                
                Serial.println(">>> TIEP TUC CHAY");
                Serial.print(">>> Da phat hien: ");
                Serial.print(crossLineCount);
                Serial.print(" line. Danh sach ban: ");
                for(int i = 0; i < tableCount; i++) {
                    Serial.print(targetCrossLines[i]);
                    if(i < tableCount - 1) Serial.print(", ");
                }
                Serial.println();
            }
            else {
                analogWrite(motorA1, 0);
                analogWrite(motorA2, 0);
                analogWrite(motorB1, 0);
                analogWrite(motorB2, 0);
                delay(5);
                return;
            }
        }
        else if(isWaitingForConfirmation) {
            // Wait for confirmation delay (robot still runs)
            if(currentTime - crossLineDetectedTime >= CROSS_LINE_CONFIRM_DELAY) {
                crossLineCount++;
                isWaitingForConfirmation = false;
                
                Serial.print(">>> PHAT HIEN LINE #");
                Serial.print(crossLineCount);
                Serial.print(". Danh sach ban: ");
                for(int i = 0; i < tableCount; i++) {
                    Serial.print(targetCrossLines[i]);
                    if(i < tableCount - 1) Serial.print(", ");
                }
                Serial.println();
                
                if(isTargetTable(crossLineCount)) {
                    isStoppedByCrossLine = true;
                    crossLineStopTime = millis();
                    
                    analogWrite(motorA1, 0);
                    analogWrite(motorA2, 0);
                    analogWrite(motorB1, 0);
                    analogWrite(motorB2, 0);
                    
                    Serial.print(">>> DUNG TAI BAN SO ");
                    Serial.print(crossLineCount);
                    Serial.println(" - DUNG XE 5 GIAY...");
                    
                    digitalWrite(buzzer, HIGH);
                    delay(200);
                    digitalWrite(buzzer, LOW);
                    
                    // Phát tín hiệu còi bị động khi đến bàn
                    playTableArrivalSound();
                    
                    delay(5);
                    return;
                }
                else {
                    Serial.println(">>> Khong phai ban can dung - TIEP TUC CHAY");
                }
            }
        }
        else {
            // Check for cross-line
            if(detectCrossLine()) {
                isWaitingForConfirmation = true;
                crossLineDetectedTime = millis();
                Serial.println(">>> Phat hien line chan ngang - Se dung sau 1 giay...");
            }
        }
        
        // ======================================================
        // PID ADAPTIVE TỐI ƯU CHO CUA GÓC NHỎ
        // ======================================================
        errorDerivative = abs(error - previousError);
        
        // Phát hiện cua góc nhỏ (dựa trên giá trị error lớn)
        if(abs(error) > tightTurnThreshold) {
            tightTurnCounter++;
            if(tightTurnCounter >= TIGHT_TURN_MIN_COUNT) {
                isTightTurn = true;
            }
        } else {
            tightTurnCounter = 0;
            isTightTurn = false;
        }
        
        // Phát hiện cua gấp (dựa trên đạo hàm)
        isSharpTurn = (errorDerivative > sharpTurnThreshold);
        
        // Kết hợp cả hai điều kiện
        bool isTurning = isSharpTurn || isTightTurn;
        
        // Adaptive error smoothing - GIẢM LỌC ĐỂ NHANH NHẠY
        double absError = abs(error);
        double currentAlpha;
        
        if(isTurning) {
            currentAlpha = errorAlphaSharp;  // Lọc ít khi cua
        }
        else if(absError > 2.5) {
            currentAlpha = errorAlphaHigh;   // Lọc vừa
        }
        else {
            currentAlpha = errorAlpha;       // Lọc bình thường
        }
        
        smoothedError = currentAlpha * smoothedError + (1.0 - currentAlpha) * error;
        Input = smoothedError;
        
        // Adaptive PID tuning CHO CUA GÓC NHỎ
        if(isTurning) {
            // Khi cua góc nhỏ, dùng thông số mạnh và nhanh
            myPID.SetTunings(Kp_sharp, Ki, Kd_sharp);
            myPID.SetSampleTime(6);  // GIẢM XUỐNG 6ms ĐỂ PHẢN ỨNG NHANH
        }
        else {
            // Khi đi thẳng, dùng thông số mềm
            myPID.SetTunings(Kp, Ki, Kd);
            myPID.SetSampleTime(8);  // Tăng lên 8ms
        }
        
        myPID.Compute();
        
        // Rate limiting - TĂNG GIỚI HẠN ĐỂ PHẢN ỨNG NHANH
        double maxChange;
        if(isTurning) {
            maxChange = maxCorrectionChangeSharp;  // Cho phép thay đổi lớn
        }
        else {
            if(absError > 3.0) {
                maxChange = 30.0;  // Thay đổi nhanh khi lệch nhiều
            }
            else if(absError > 2.0) {
                maxChange = 25.0;  // Thay đổi vừa
            }
            else {
                maxChange = maxCorrectionChange;  // Thay đổi chậm
            }
        }
        
        double correctionChange = Output - lastCorrection;
        if(abs(correctionChange) > maxChange) {
            Output = lastCorrection + (correctionChange > 0 ? maxChange : -maxChange);
        }
        lastCorrection = Output;
        
        previousError = error;
        
        // Gọi hàm điều khiển motor đã tối ưu
        motorControl(Output);
        
        delay(6);  // GIẢM XUỐNG 6ms ĐỂ PHẢN HỒI NHANH HƠN
    }
    
    updateLCD();
}

// ======================================================
// HÀM ĐỌC CẢM BIẾN VỚI CALIBRATION
// ======================================================
void do_line(void) {
    #if USE_ANALOG_SENSORS
        // Đọc giá trị analog với lọc nhiễu
        int val0 = readSensor(Line_0);
        int val1 = readSensor(Line_1);
        int val2 = readSensor(Line_2);
        int val3 = readSensor(Line_3);
        int val4 = readSensor(Line_4);
        
        // Xác định trạng thái cảm biến dựa trên chế độ
        if(sensorMode == SENSOR_MODE_CALIB && isCalibrated) {
            // Dùng ngưỡng đã calibration
            ss0 = (val0 > sensorThreshold[0]) ? 1 : 0;
            ss1 = (val1 > sensorThreshold[1]) ? 1 : 0;
            ss2 = (val2 > sensorThreshold[2]) ? 1 : 0;
            ss3 = (val3 > sensorThreshold[3]) ? 1 : 0;
            ss4 = (val4 > sensorThreshold[4]) ? 1 : 0;
        } else {
            // Dùng ngưỡng mặc định
            ss0 = (val0 > defaultThreshold) ? 1 : 0;
            ss1 = (val1 > defaultThreshold) ? 1 : 0;
            ss2 = (val2 > defaultThreshold) ? 1 : 0;
            ss3 = (val3 > defaultThreshold) ? 1 : 0;
            ss4 = (val4 > defaultThreshold) ? 1 : 0;
        }
        
        // Debug thông tin cảm biến (mỗi giây)
        unsigned long currentTime = millis();
        if(currentTime - lastSensorDebug > SENSOR_DEBUG_INTERVAL && mode_Run == 1) {
            lastSensorDebug = currentTime;
            Serial.print("Sensors: ");
            Serial.print(val0); Serial.print(" ");
            Serial.print(val1); Serial.print(" ");
            Serial.print(val2); Serial.print(" ");
            Serial.print(val3); Serial.print(" ");
            Serial.print(val4); Serial.print(" | ");
            Serial.print(ss0); Serial.print(ss1); Serial.print(ss2);
            Serial.print(ss3); Serial.print(ss4);
            Serial.print(" Error:");
            Serial.print(error, 1);
            Serial.print(" Tight:");
            Serial.println(isTightTurn ? "YES" : "NO");
        }
    #else
        // Digital sensor code
        ss0 = digitalRead(Line_0);
        ss1 = digitalRead(Line_1);
        ss2 = digitalRead(Line_2);
        ss3 = digitalRead(Line_3);
        ss4 = digitalRead(Line_4);
    #endif

    // Calculate error based on line position
    if ((ss0 == 0) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
        error = 4;    
    }
    else if ((ss0 == 0) && (ss1 == 0) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
        error = 3;
    } 
    else if ((ss0 == 1) && (ss1 == 0) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
        error = 2;
    } 
    else if ((ss0 == 1) && (ss1 == 0) && (ss2 == 0) && (ss3 == 1) && (ss4 == 1)) {
        error = 1;
    } 
    else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 0) && (ss3 == 1) && (ss4 == 1)) {
        error = 0;  // Line centered
    } 
    else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 0) && (ss3 == 0) && (ss4 == 1)) {
        error = -1;
    }
    else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 0) && (ss4 == 1)) {
        error = -2;
    }
    else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 0) && (ss4 == 0)) {
        error = -3;
    }
    else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 0)) {
        error = -4;
    }
    else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
        // All sensors see line (intersection or wide line)
        if(error == -4) error = -5;
        else if(error == 4) error = 5;
    }
}

// ======================================================
// MOTOR CONTROL TỐI ƯU CHO CUA GÓC NHỎ
// ======================================================
void motorControl(int16_t duty_value) {
    int16_t speed_a, speed_b;
    
    // ======================================================
    // 1. ĐIỀU CHỈNH TỐC ĐỘ THÔNG MINH CHO GÓC NHỎ
    // ======================================================
    double absError = abs(smoothedError);
    int currentBaseSpeed = speed_robot;
    
    // GIẢM ÍT TỐC ĐỘ KHI CUA GÓC NHỎ
    if(isTightTurn || isSharpTurn) {
        // Khi cua góc nhỏ, giảm tốc ít hơn để giữ tốc độ
        if(absError > 3.5) {
            currentBaseSpeed = (int)(speed_robot * 0.8);  // GIẢM ÍT HƠN
        }
        else if(absError > 2.5) {
            currentBaseSpeed = (int)(speed_robot * 0.85); // GIẢM RẤT ÍT
        }
        else if(absError > 1.5) {
            currentBaseSpeed = (int)(speed_robot * 0.9);  // GIẢM CỰC ÍT
        }
    }
    else {
        // Khi đi thẳng
        if(absError > 3.0) {
            currentBaseSpeed = (int)(speed_robot * 0.75);
        }
        else if(absError > 2.0) {
            currentBaseSpeed = (int)(speed_robot * 0.85);
        }
        else if(absError > 1.0) {
            currentBaseSpeed = (int)(speed_robot * 0.92);
        }
    }
    
    int speed_zero = currentBaseSpeed / 2;
    
    // ======================================================
    // 2. DEADZONE NHỎ ĐỂ NHẠY HƠN
    // ======================================================
    int deadZone;
    if(isTightTurn || isSharpTurn) {
        deadZone = DEADZONE_SHARP;  // Deadzone rất nhỏ khi cua góc nhỏ
    }
    else {
        if(absError > 3.0) {
            deadZone = 4;  // Deadzone nhỏ
        }
        else if(absError > 2.0) {
            deadZone = 3;  // Deadzone rất nhỏ
        }
        else {
            deadZone = DEADZONE_NORMAL;
        }
    }
    
    if(abs(duty_value) < deadZone) {
        duty_value = 0;
    }
    
    // ======================================================
    // 3. TĂNG GIỚI HẠN CHO CUA NHANH
    // ======================================================
    if(duty_value > 1) {
        speed_b = -speed_zero;
        speed_a = duty_value;
        
        int maxAdjust;
        if(isTightTurn || isSharpTurn) {
            maxAdjust = 150;  // TĂNG GIỚI HẠN CHO CUA NHANH
        }
        else {
            if(absError > 3.0) {
                maxAdjust = 120;
            }
            else if(absError > 2.0) {
                maxAdjust = 140;
            }
            else {
                maxAdjust = 160;  // TĂNG CAO KHI ỔN ĐỊNH
            }
        }
        
        if(speed_a > maxAdjust) speed_a = maxAdjust;
    }
    else if(duty_value == 0) {
        speed_a = speed_b = 0;
    }
    else if(duty_value < -1) {
        speed_a = -speed_zero;
        speed_b = -duty_value;
        
        int maxAdjust;
        if(isTightTurn || isSharpTurn) {
            maxAdjust = 150;  // TĂNG GIỚI HẠN CHO CUA NHANH
        }
        else {
            if(absError > 3.0) {
                maxAdjust = 120;
            }
            else if(absError > 2.0) {
                maxAdjust = 140;
            }
            else {
                maxAdjust = 160;  // TĂNG CAO KHI ỔN ĐỊNH
            }
        }
        
        if(speed_b > maxAdjust) speed_b = maxAdjust;
    }
    
    // ======================================================
    // 4. GIẢM LỌC ĐỂ PHẢN ỨNG NHANH
    // ======================================================
    static int16_t last_speed_a = 0, last_speed_b = 0;
    float motorSmooth;
    
    if(isTightTurn || isSharpTurn) {
        motorSmooth = motorSmoothSharp;  // LỌC ÍT KHI CUA
    }
    else {
        motorSmooth = motorSmoothNormal;
    }
    
    // Áp dụng bộ lọc
    speed_a = (int16_t)(motorSmooth * last_speed_a + (1.0 - motorSmooth) * speed_a);
    speed_b = (int16_t)(motorSmooth * last_speed_b + (1.0 - motorSmooth) * speed_b);
    
    last_speed_a = speed_a;
    last_speed_b = speed_b;
    
    // ======================================================
    // 5. ĐIỀU KHIỂN MOTOR VỚI TỐC ĐỘ CAO
    // ======================================================
    int final_speed_a = speed_a + speed_zero;
    int final_speed_b = speed_b + speed_zero;
    
    // Đảm bảo tốc độ không vượt quá 255
    if(final_speed_a > 255) final_speed_a = 255;
    if(final_speed_b > 255) final_speed_b = 255;
    if(final_speed_a < 0) final_speed_a = 0;
    if(final_speed_b < 0) final_speed_b = 0;
    
    analogWrite(motorB1, final_speed_a);
    analogWrite(motorA1, final_speed_b);
    analogWrite(motorA2, 0);
    analogWrite(motorB2, 0);
    
    // Debug thông tin motor
    static unsigned long lastMotorDebug = 0;
    if(millis() - lastMotorDebug > 800 && mode_Run == 1) {
        lastMotorDebug = millis();
        Serial.print("Motor: A=");
        Serial.print(final_speed_a);
        Serial.print(" B=");
        Serial.print(final_speed_b);
        Serial.print(" Duty=");
        Serial.print(duty_value);
        Serial.print(" Error=");
        Serial.print(smoothedError, 2);
        Serial.print(" Tight=");
        Serial.println(isTightTurn ? "YES" : "NO");
    }
}

// ======================================================
// CÁC HÀM HỆ THỐNG GIỮ NGUYÊN
// ======================================================

// Detect cross-line (>= 3 sensors detect line)
bool detectCrossLine(void) {
    int detectedCount = 0;
    if(ss0 == 0) detectedCount++;
    if(ss1 == 0) detectedCount++;
    if(ss2 == 0) detectedCount++;
    if(ss3 == 0) detectedCount++;
    if(ss4 == 0) detectedCount++;
    
    return (detectedCount >= CROSS_LINE_THRESHOLD);
}

// Check if current line count is in target table list
bool isTargetTable(int lineCount) {
    if(tableCount == 0) return false;
    
    for(int i = 0; i < tableCount; i++) {
        if(targetCrossLines[i] == lineCount) {
            return true;
        }
    }
    return false;
}

// Get table position in list (returns 1-based index)
int getTablePosition(int lineCount) {
    if(tableCount == 0) return 0;
    
    for(int i = 0; i < tableCount; i++) {
        if(targetCrossLines[i] == lineCount) {
            return i + 1;
        }
    }
    return 0;
}

// Play notification sound when arriving at table
void playTableArrivalSound() {
    // Phát chuỗi tín hiệu: 3 tiếng beep ngắn
    tone(passiveBuzzer, 1000, 200);  // Tần số 1000Hz, 200ms
    delay(250);
    tone(passiveBuzzer, 1000, 200);
    delay(250);
    tone(passiveBuzzer, 1500, 300);  // Nốt cao hơn, dài hơn
    delay(350);
    noTone(passiveBuzzer);
}

// Check if all target tables have been reached
bool allTablesReached() {
    if(tableCount == 0) return false;
    
    for(int i = 0; i < tableCount; i++) {
        if(crossLineCount < targetCrossLines[i]) {
            return false;
        }
    }
    return true;
}

// Clear table list and reset counters
void clearTableList() {
    tableCount = 0;
    inputNumber = 0;
    numberConfirmed = false;
    currentTableIndex = 0;
    crossLineCount = 0;
    isStoppedByCrossLine = false;
    isWaitingForConfirmation = false;
    for(int i = 0; i < MAX_TABLES; i++) {
        targetCrossLines[i] = 0;
    }
    Serial.println(">>> Da clear danh sach ban. San sang nhap danh sach moi!");
}

// Update LCD display
void updateLCD() {
    unsigned long currentTime = millis();
    
    if(currentTime - lastLCDUpdate < LCD_UPDATE_INTERVAL) {
        return;
    }
    lastLCDUpdate = currentTime;
    
    if(mode_Run == 1) {
        // Line 1: Status
        lcd.setCursor(0, 0);
        if(isStoppedByCrossLine) {
            int tablePos = getTablePosition(crossLineCount);
            lcd.print("Ban so ");
            lcd.print(tablePos);
            int used = 7 + (tablePos < 10 ? 1 : 2);
            while(used < 16) {
                lcd.print(" ");
                used++;
            }
        }
        else if(isWaitingForConfirmation) {
            lcd.print("Dang nhan mon");
            int used = 13;
            while(used < 16) {
                lcd.print(" ");
                used++;
            }
        }
        else {
            lcd.print("AUTO Spd:");
            if(speed_robot < 100) lcd.print(" ");
            lcd.print(speed_robot);
            
            // Hiển thị chế độ cảm biến
            lcd.print(" ");
            #if USE_ANALOG_SENSORS
                if(sensorMode == SENSOR_MODE_CALIB) {
                    lcd.print("C");
                } else {
                    lcd.print("D");
                }
            #endif
            
            int used = 9;
            if(speed_robot < 100) used++;
            int temp = speed_robot;
            int digits = 0;
            do {
                digits++;
                temp /= 10;
            } while(temp > 0);
            used += digits + 2; // +2 cho khoảng trắng và ký tự chế độ
            
            while(used < 16) {
                lcd.print(" ");
                used++;
            }
        }
        
        // Line 2: Info
        lcd.setCursor(0, 1);
        if(isStoppedByCrossLine) {
            unsigned long stopRemaining = (CROSS_LINE_STOP_DURATION - (currentTime - crossLineStopTime)) / 1000;
            lcd.print("Dung lai: ");
            if(stopRemaining < 10) lcd.print(" ");
            lcd.print(stopRemaining);
            lcd.print("s");
            int used = 10 + (stopRemaining < 10 ? 1 : 2) + 1;
            while(used < 16) {
                lcd.print(" ");
                used++;
            }
        }
        else if(isWaitingForConfirmation) {
            lcd.print("Ban: ");
            lcd.print(crossLineCount + 1);
            int used = 5 + ((crossLineCount + 1) < 10 ? 1 : 2);
            while(used < 16) {
                lcd.print(" ");
                used++;
            }
        }
        else {
            lcd.print("Line: ");
            lcd.print(crossLineCount);
            int used = 6 + (crossLineCount < 10 ? 1 : 2);
            
            // Hiển thị sensor mode nếu có không gian
            if(used <= 10) {
                lcd.print(" ");
                #if USE_ANALOG_SENSORS
                    if(sensorMode == SENSOR_MODE_CALIB) {
                        lcd.print("[CAL]");
                        used += 5;
                    } else {
                        lcd.print("[DEF]");
                        used += 5;
                    }
                #endif
            }
            
            while(used < 16) {
                lcd.print(" ");
                used++;
            }
        }
    }
    else {
        if(numberConfirmed && tableCount > 0) {
            lcd.setCursor(0, 0);
            int listLength = 0;
            int maxDisplay = 0;
            for(int i = 0; i < tableCount; i++) {
                int numLen = (targetCrossLines[i] < 10) ? 1 : 2;
                int totalLen = (i > 0) ? 1 + numLen : numLen;
                if(listLength + totalLen <= 12) {
                    listLength += totalLen;
                    maxDisplay = i + 1;
                }
                else {
                    break;
                }
            }
            
            lcd.print("Ban:");
            int used = 4;
            for(int i = 0; i < maxDisplay; i++) {
                if(i > 0) {
                    lcd.print(",");
                    used++;
                }
                lcd.print(targetCrossLines[i]);
                used += (targetCrossLines[i] < 10) ? 1 : 2;
            }
            if(tableCount > maxDisplay) {
                lcd.print("...");
                used += 3;
            }
            while(used < 16) {
                lcd.print(" ");
                used++;
            }
            
            lcd.setCursor(0, 1);
            if(tableCount > maxDisplay) {
                int used2 = 0;
                for(int i = maxDisplay; i < tableCount && used2 < 16; i++) {
                    if(i > maxDisplay) {
                        lcd.print(",");
                        used2++;
                    }
                    lcd.print(targetCrossLines[i]);
                    used2 += (targetCrossLines[i] < 10) ? 1 : 2;
                }
                while(used2 < 16) {
                    lcd.print(" ");
                    used2++;
                }
            }
            else {
                lcd.print("Nhan B de chay");
                int used2 = 15;
                while(used2 < 16) {
                    lcd.print(" ");
                    used2++;
                }
            }
        }
        else {
            lcd.setCursor(0, 0);
            if(inputNumber > 0) {
                lcd.print("Nhap: ");
                lcd.print(inputNumber);
                lcd.print(" Nhan A");
                int used = 6 + (inputNumber < 10 ? 1 : 2) + 7;
                while(used < 16) {
                    lcd.print(" ");
                    used++;
                }
            }
            else {
                lcd.print("Nhap so ban:");
                int used = 12;
                while(used < 16) {
                    lcd.print(" ");
                    used++;
                }
            }
            
            lcd.setCursor(0, 1);
            if(numberConfirmed && tableCount > 0) {
                lcd.print("Nhan B de chay");
                int used = 15;
                while(used < 16) {
                    lcd.print(" ");
                    used++;
                }
            }
            else {
                lcd.print("1-9|A:Xac nhan");
                int used = 14;
                while(used < 16) {
                    lcd.print(" ");
                    used++;
                }
            }
        }
    }
}

// Manual control handler
void handleManualControl() {
    if (state == 'X') {
        DOF_C = 1;
    }
    else if (state == 'x') {
        DOF_C = 0;
    }

    if (state == 'W') {
        tay_kep.write(60);      
    }
    else if (state == 'w') {
        tay_kep.write(0);
    }

    if (state == '0') {
        vSpeed = 0;
    }
    else if (state == '4') {
        vSpeed = 100;
    }
    else if (state == '6') {
        vSpeed = 155;
    }
    else if (state == '7') {
        vSpeed = 180;
    }
    else if (state == '8') {
        vSpeed = 200;
    }
    else if (state == '9') {
        vSpeed = 230;
    }
    else if (state == 'q') {
        vSpeed = 255;
    }

    if (state == 'F') {
        if(DOF_C == 1) { 
            step_nang_duoi--;
            delay(5);
            if(step_nang_duoi < 0) step_nang_duoi = 0;
            nang_duoi.write(step_nang_duoi);
        }
        else { 
            analogWrite(motorB1, vSpeed);
            analogWrite(motorA1, vSpeed);
            analogWrite(motorA2, 0);
            analogWrite(motorB2, 0);
        }
    }
    else if (state == 'G') { 
        analogWrite(motorA1, vSpeed); 
        analogWrite(motorA2, 0);
        analogWrite(motorB1, 0);    
        analogWrite(motorB2, 0);
    }
    else if (state == 'I') {   
        analogWrite(motorA1, 0); 
        analogWrite(motorA2, 0);
        analogWrite(motorB1, vSpeed);      
        analogWrite(motorB2, 0);
    }
    else if (state == 'B') { 
        if(DOF_C == 1) {   
            step_nang_duoi++;
            delay(5);
            if(step_nang_duoi > 60) step_nang_duoi = 60;
            nang_duoi.write(step_nang_duoi);
        }
        else {
            analogWrite(motorA1, 0);
            analogWrite(motorB1, 0);
            analogWrite(motorB2, vSpeed);
            analogWrite(motorA2, vSpeed);
        }
    }
    else if (state == 'H') {  
        analogWrite(motorA1, 0);   
        analogWrite(motorA2, vSpeed);
        analogWrite(motorB1, 0); 
        analogWrite(motorB2, 0);
    }
    else if (state == 'J') {  
        analogWrite(motorA1, 0);   
        analogWrite(motorA2, 0);
        analogWrite(motorB1, 0);   
        analogWrite(motorB2, vSpeed);
    }
    else if (state == 'R') {  
        if(DOF_C == 1) {
            step_quay_truc++;
            delay(5);
            if(step_quay_truc > 120) step_quay_truc = 120; 
            quay_truc.write(step_quay_truc);
        }
        else { 
            analogWrite(motorA1, 0);
            analogWrite(motorA2, vSpeed);
            analogWrite(motorB1, vSpeed);
            analogWrite(motorB2, 0);
        }
    }
    else if (state == 'L') {  
        if(DOF_C == 1) {
            step_quay_truc--;
            delay(5);
            if(step_quay_truc < 0) step_quay_truc = 0;
            quay_truc.write(step_quay_truc); 
        }
        else {
            analogWrite(motorA1, vSpeed);
            analogWrite(motorA2, 0);
            analogWrite(motorB1, 0);
            analogWrite(motorB2, vSpeed);
        }
    }
    else if (state == 'S') {   
        analogWrite(motorA1, 0);
        analogWrite(motorA2, 0);
        analogWrite(motorB1, 0);
        analogWrite(motorB2, 0);
    }

    if (state == 'V') {
        digitalWrite(relay, HIGH);
    } 
    else if (state == 'v') {
        digitalWrite(relay, LOW);
    }
}

// Handle keypad input
void handleKeypad() {
    if (!keypadEnabled) return;
    
    char key = keypad.getKey();
    
    if (key) {
        keypadState = key;
        Serial.print("Keypad: ");
        Serial.println(key);
        
        digitalWrite(buzzer, HIGH);
        delay(50);
        digitalWrite(buzzer, LOW);
    }
}
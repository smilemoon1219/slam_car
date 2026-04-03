#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_LSM6DS3TRC.h>
#include <ESP32Encoder.h>

// ================= 引脚与参数定义 =================
#define LED_PIN 48
#define I2C_SDA 12
#define I2C_SCL 13

// --- 电机 PWM 引脚 (AT8236驱动) 🌟 已对调 IN1/IN2 修复全体倒车 ---
#define M4_IN1 9  // FL 左前
#define M4_IN2 46
#define M2_IN1 16 // RL 左后
#define M2_IN2 15
#define M3_IN1 3  // FR 右前
#define M3_IN2 8
#define M1_IN1 5  // RR 右后
#define M1_IN2 4

// --- 硬件 PWM 通道 (0-7) ---
#define CH_FL_FWD 0
#define CH_FL_REV 1
#define CH_RL_FWD 2
#define CH_RL_REV 3
#define CH_FR_FWD 4
#define CH_FR_REV 5
#define CH_RR_FWD 6
#define CH_RR_REV 7

// --- 编码器 A/B 相引脚 ---
#define ENC_FL_A 11
#define ENC_FL_B 10
#define ENC_RL_A 18
#define ENC_RL_B 17
#define ENC_FR_A 19
#define ENC_FR_B 20
#define ENC_RR_A 7  
#define ENC_RR_B 6

// --- 机器人物理参数 (适配 528 大电机与麦轮) ---
const float WHEEL_RADIUS = 0.040;      // 麦轮的实际半径 (40mm)
const float TRACK_WIDTH = 0.18;        // 轮距：左右轮中心距离
const float WHEEL_BASE = 0.16;         // 轴距：前后轮中心距离 
const int PPR = 2882;                  // 131减速比 * 11线 * 2倍频

// ================= 全局对象 =================
Adafruit_LSM6DS3TRC lsm6ds;
bool imuReady = false;
ESP32Encoder encFL, encRL, encFR, encRR;

// ================= 运动学与控制变量 =================
float target_vx = 0.0, target_vy = 0.0, target_vth = 0.0;  
float target_w_fl=0, target_w_fr=0, target_w_rl=0, target_w_rr=0;
float actual_w_fl=0, actual_w_fr=0, actual_w_rl=0, actual_w_rr=0;

unsigned long last_time = 0;
const int LOOP_PERIOD = 20;      
unsigned long last_cmd_time = 0;

// ================= PID 控制器结构体 =================
struct PID {
  float kp, ki;
  float integral;
  float max_output;
  int deadband; // 死区补偿值 

  int compute(float target, float current) {
    float error = target - current;
    integral += error;
    integral = constrain(integral, -1000, 1000);
    
    // 基础 PID 计算
    float output = kp * error + ki * integral;

    // 死区补偿 (前馈控制)
    if (target > 0.01) {
      if (output > 0 && output < deadband) output = deadband; 
    } else if (target < -0.01) {
      if (output < 0 && output > -deadband) output = -deadband;
    } else {
      // 目标速度为0，立刻清空积分，防止原地发抖
      integral = 0;
      output = 0;
    }

    return constrain((int)output, -max_output, max_output);
  }
};

// 实例：假设死区阈值测出来是 40
PID pidFL = {35.0, 0.6, 0, 250, 60};
PID pidFR = {35.0, 0.6, 0, 250, 60};
PID pidRL = {35.0, 0.6, 0, 250, 60};
PID pidRR = {35.0, 0.6, 0, 250, 60};

// ================= 底层电机驱动 =================
void setMotor(int ch_fwd, int ch_rev, int pwm) {
  pwm = constrain(pwm, -250, 250);
  if (pwm > 0) {
    ledcWrite(ch_fwd, pwm); ledcWrite(ch_rev, 0);
  } else if (pwm < 0) {
    ledcWrite(ch_fwd, 0); ledcWrite(ch_rev, -pwm);
  } else {
    ledcWrite(ch_fwd, 0); ledcWrite(ch_rev, 0);
  }
}

void applyChassisPWM(int pwm_fl, int pwm_fr, int pwm_rl, int pwm_rr) {
  setMotor(CH_FL_FWD, CH_FL_REV, pwm_fl);
  setMotor(CH_RL_FWD, CH_RL_REV, pwm_rl);
  setMotor(CH_FR_FWD, CH_FR_REV, pwm_fr);
  setMotor(CH_RR_FWD, CH_RR_REV, pwm_rr);
}

// ================= 通信解析 =================
void parseSerialCommand() {
  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    if (data.startsWith("CMD,")) {
      int firstComma = data.indexOf(',');
      int secondComma = data.indexOf(',', firstComma + 1);
      int thirdComma = data.indexOf(',', secondComma + 1);
      
      if (firstComma > 0 && secondComma > 0 && thirdComma > 0) {
        target_vx = data.substring(firstComma + 1, secondComma).toFloat();
        target_vy = data.substring(secondComma + 1, thirdComma).toFloat();
        target_vth = data.substring(thirdComma + 1).toFloat();
        last_cmd_time = millis(); // 成功接收指令，更新看门狗时间
      }
    }
  }
}

// ================= 初始化 =================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  
  // 1. PWM 绑定
  int freq = 10000; 
  int res = 8;      
  ledcSetup(CH_FL_FWD, freq, res); ledcAttachPin(M4_IN1, CH_FL_FWD);
  ledcSetup(CH_FL_REV, freq, res); ledcAttachPin(M4_IN2, CH_FL_REV);
  ledcSetup(CH_RL_FWD, freq, res); ledcAttachPin(M2_IN1, CH_RL_FWD);
  ledcSetup(CH_RL_REV, freq, res); ledcAttachPin(M2_IN2, CH_RL_REV);
  ledcSetup(CH_FR_FWD, freq, res); ledcAttachPin(M3_IN1, CH_FR_FWD);
  ledcSetup(CH_FR_REV, freq, res); ledcAttachPin(M3_IN2, CH_FR_REV);
  ledcSetup(CH_RR_FWD, freq, res); ledcAttachPin(M1_IN1, CH_RR_FWD);
  ledcSetup(CH_RR_REV, freq, res); ledcAttachPin(M1_IN2, CH_RR_REV);
  applyChassisPWM(0, 0, 0, 0);

  // 2. 硬件编码器
  ESP32Encoder::useInternalWeakPullResistors = UP;
  encFL.attachHalfQuad(ENC_FL_A, ENC_FL_B);
  encRL.attachHalfQuad(ENC_RL_A, ENC_RL_B);
  encFR.attachHalfQuad(ENC_FR_A, ENC_FR_B);
  encRR.attachHalfQuad(ENC_RR_A, ENC_RR_B);
  encFL.clearCount(); encRL.clearCount(); encFR.clearCount(); encRR.clearCount();

  // 3. IMU
  Wire.begin(I2C_SDA, I2C_SCL);
  if (lsm6ds.begin_I2C(0x6A, &Wire) || lsm6ds.begin_I2C(0x6B, &Wire)) {
    imuReady = true;
    lsm6ds.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
    lsm6ds.setGyroRange(LSM6DS_GYRO_RANGE_1000_DPS);
  }
}

// ================= 主循环 =================
void loop() {
  unsigned long now = millis();
  
  // 🌟 安全看门狗：如果 500ms 没收到上位机的新指令，小车立刻急刹车
  // if (now - last_cmd_time > 500) {
  //   target_vx = 0; target_vy = 0; target_vth = 0;
  // }

  parseSerialCommand();

  if (now - last_time >= LOOP_PERIOD) {
    float dt = (now - last_time) / 1000.0;
    last_time = now;
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));

    // 1. 读取实际轮速 (rad/s)
    float factor = (2.0 * PI) / (PPR * dt); 
    actual_w_fl = encFL.getCount() * factor; encFL.clearCount();
    actual_w_rl = encRL.getCount() * factor; encRL.clearCount();
    actual_w_fr = encFR.getCount() * factor; encFR.clearCount();
    actual_w_rr = encRR.getCount() * factor; encRR.clearCount();

    // --------------------------------------------------------
    // 🌟 麦克纳姆轮模式 - 正运动学 (计算实际底盘速度，用于 Odom)
    // --------------------------------------------------------
    // 将右侧电机的反馈数据取反，统一转化为“向前转为正”的逻辑
    float w_fl = actual_w_fl;
    float w_rl = actual_w_rl;
    float w_fr = -actual_w_fr; 
    float w_rr = -actual_w_rr; 

    // 麦轮旋转力臂
    float L_mecanum = (WHEEL_BASE / 2.0) + (TRACK_WIDTH / 2.0);

    // 麦轮正运动学公式 (ROS标准右手坐标系)
    float actual_vx = (w_fl + w_fr + w_rl + w_rr) * WHEEL_RADIUS / 4.0;
    float actual_vy = (-w_fl + w_fr + w_rl - w_rr) * WHEEL_RADIUS / 4.0;
    float actual_wz = (-w_fl + w_fr - w_rl + w_rr) * WHEEL_RADIUS / (4.0 * L_mecanum);

    // 向上位机发送底盘实际速度
     Serial.printf("VEL,%.3f,%.3f,%.3f\n", actual_vx, actual_vy, actual_wz);

    // --------------------------------------------------------
    // 🌟 麦克纳姆轮模式 - 逆运动学 (根据目标指令计算轮子应该转多快)
    // --------------------------------------------------------
    
    // 左侧同轴
    target_w_fl = (target_vx - target_vy - target_vth * L_mecanum) / WHEEL_RADIUS;
    target_w_rl = (target_vx + target_vy - target_vth * L_mecanum) / WHEEL_RADIUS;
    
    // 右侧同轴 (物理反装，最终输出加负号强制反转推车)
    target_w_fr = -(target_vx + target_vy + target_vth * L_mecanum) / WHEEL_RADIUS;  
    target_w_rr = -(target_vx - target_vy + target_vth * L_mecanum) / WHEEL_RADIUS;

    // 4. PID 计算与输出
    int pwm_fl = pidFL.compute(target_w_fl, actual_w_fl);
    int pwm_fr = pidFR.compute(target_w_fr, actual_w_fr);
    int pwm_rl = pidRL.compute(target_w_rl, actual_w_rl);
    int pwm_rr = pidRR.compute(target_w_rr, actual_w_rr);
    
    applyChassisPWM(pwm_fl, pwm_fr, pwm_rl, pwm_rr);
    
    // 调试输出 (调参结束后，记得注释掉这行，并打开上面 VEL 那一行的注释)
    // Serial.printf("FL T:%.2f A:%.2f P:%d | FR T:%.2f A:%.2f P:%d | RL T:%.2f A:%.2f P:%d | RR T:%.2f A:%.2f P:%d\n",
    //               target_w_fl, actual_w_fl, pwm_fl,
    //               target_w_fr, actual_w_fr, pwm_fr,
    //               target_w_rl, actual_w_rl, pwm_rl,
    //               target_w_rr, actual_w_rr, pwm_rr);
  }
}
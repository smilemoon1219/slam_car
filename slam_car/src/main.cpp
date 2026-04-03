#include <Arduino.h>

// 定义你的 LED 引脚
#define LED_PIN 48

void setup() {
  // 初始化串口（虽然只是点灯，但加上串口打印更容易排查卡死问题）
  Serial.begin(115200);
  
  // 将引脚配置为输出模式
  pinMode(LED_PIN, OUTPUT);
  
  Serial.println("点灯程序启动！");
}

void loop() {
  digitalWrite(LED_PIN, HIGH);   // 输出高电平（点亮）
  Serial.println("LED 亮");
  delay(1000);                   // 保持 1 秒
  
  digitalWrite(LED_PIN, LOW);    // 输出低电平（熄灭）
  Serial.println("LED 灭");
  delay(1000);                   // 保持 1 秒
}
#include "DFRobot_WY6005.h"
#include <Adafruit_SSD1306.h>
#include "driver/mcpwm.h"
#include "soc/mcpwm_struct.h" 
#include "soc/mcpwm_reg.h"
#include "esp_timer.h"
#include "key.h" 
#define SDA_PIN 1
#define SCL_PIN 2
#define OLED_ADDR 0x3C

// 左电机
#define LEFT_MOTOR_EN_PIN   12       // 左电机EN引脚
#define LEFT_MOTOR_DIR_PIN  13      // 左电机方向引脚

// 右电机
#define RIGHT_MOTOR_EN_PIN  14      // 右电机EN引脚
#define RIGHT_MOTOR_DIR_PIN 21     // 右电机方向引脚

// 调试开关：设置为1启用调试打印，设置为0禁用调试打印
#define DEBUG_ENABLE 0

Adafruit_SSD1306 display(128, 64, &Wire, -1);
DFRobot_WY6005 wy6005(&Serial1, 1000, SERIAL_8N1, 40, 41);

#define MOTOR_STEP_PIN 12 
#define MOTOR_DIRECTION_PIN 13

// 配置单线模式参数
#define LINE_NUM    3        // 第4行
#define START_POINT 14    // 起始点28
#define END_POINT   45   // 结束点36
#define TOTAL_POINTS (END_POINT - START_POINT + 1)  // 总点数

// 区域划分定义
#define AREA1_START 17       // 一区起始点 17
#define AREA1_END   20       // 一区结束点20
#define AREA2_START 30       // 二区起始点
#define AREA2_END   32       // 二区结束点
#define AREA3_START 41       // 三区起始点
#define AREA3_END   43       // 三区结束点


// 计算每个区域的点数
#define AREA1_POINTS (AREA1_END - AREA1_START + 1)
#define AREA2_POINTS (AREA2_END - AREA2_START + 1)
#define AREA3_POINTS (AREA3_END - AREA3_START + 1)


// 接收的数据参数
#define DATA_HEADER_SIZE 4  // OK\r\n的大小
#define POINT_DATA_SIZE  8  // 每个点的数据大小
#define FRAME_SIZE (DATA_HEADER_SIZE + TOTAL_POINTS * POINT_DATA_SIZE)  // 一帧数据的总大小

// 定义接收缓冲区
uint8_t frameBuffer[FRAME_SIZE];
int frameIndex = 0;
bool inSyncMode = false; // 用于同步数据帧

// 存储所有点的z值
int16_t zValues[TOTAL_POINTS];
// 存储三个区域的平均值
int16_t rightArea, midArea, leftArea,threshold = 100;
// 定时器句柄
esp_timer_handle_t periodic_timer;

// 定时器中断回调函数
void IRAM_ATTR onTimer(void* arg) {
  static uint32_t timer_count = 0;
  timer_count++;
  if (timer_count % 4 == 0) {
    timer_count = 0;
    wy6005.triggerOneFrame();
  }
}

// 初始化定时器函数
void timerInit(void) {
  // 配置定时器参数
  const esp_timer_create_args_t periodic_timer_args = {
    .callback = &onTimer,     // 绑定回调函数
    .name = "periodic_timer"  // 定时器名称（可选）
  };
  
  // 创建定时器
  ESP_ERROR_CHECK(esp_timer_create(&periodic_timer_args, &periodic_timer));
  
  // 启动定时器，周期为100ms（100000微秒），重复执行
  ESP_ERROR_CHECK(esp_timer_start_periodic(periodic_timer, 100000));//us
}

//初始化需要产生PWM信号的引脚
void mcpwm_init(void)
{
  // 左电机初始化
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, LEFT_MOTOR_EN_PIN);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, LEFT_MOTOR_DIR_PIN);
  
  // 右电机初始化
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM1A, RIGHT_MOTOR_EN_PIN);
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM1B, RIGHT_MOTOR_DIR_PIN);

  // 配置MCPWM单元0（左电机）
  mcpwm_config_t pwm_config_unit0;
  pwm_config_unit0.frequency = 1000;
  pwm_config_unit0.cmpr_a = 0;
  pwm_config_unit0.cmpr_b = 0;
  pwm_config_unit0.counter_mode = MCPWM_UP_COUNTER; 
  pwm_config_unit0.duty_mode = MCPWM_DUTY_MODE_0;
  
  // 配置MCPWM单元1（右电机）
  mcpwm_config_t pwm_config_unit1;
  pwm_config_unit1.frequency = 1000;
  pwm_config_unit1.cmpr_a = 0;
  pwm_config_unit1.cmpr_b = 0;
  pwm_config_unit1.counter_mode = MCPWM_UP_COUNTER; 
  pwm_config_unit1.duty_mode = MCPWM_DUTY_MODE_0;
  
  // 初始化MCPWM
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config_unit0);
  mcpwm_init(MCPWM_UNIT_1, MCPWM_TIMER_1, &pwm_config_unit1);
}

void setSpeed(int leftSpeed, int rightSpeed)
{
  if(leftSpeed >= 0)
  {
    mcpwm_set_signal_high(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_GEN_B);
    mcpwm_set_duty_type(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_GEN_A,MCPWM_DUTY_MODE_0);
    mcpwm_set_duty(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_GEN_A,leftSpeed);
  }
  else
  {
    mcpwm_set_signal_low(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_GEN_B);
    mcpwm_set_duty_type(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_GEN_A,MCPWM_DUTY_MODE_0);
    mcpwm_set_duty(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_GEN_A,-leftSpeed);
  }
  if(rightSpeed >= 0)
  {
    mcpwm_set_signal_low(MCPWM_UNIT_1,MCPWM_TIMER_1,MCPWM_GEN_B);
    mcpwm_set_duty_type(MCPWM_UNIT_1,MCPWM_TIMER_1,MCPWM_GEN_A,MCPWM_DUTY_MODE_0);
    mcpwm_set_duty(MCPWM_UNIT_1,MCPWM_TIMER_1,MCPWM_GEN_A,rightSpeed);
  }
  else
  {
    mcpwm_set_signal_high(MCPWM_UNIT_1,MCPWM_TIMER_1,MCPWM_GEN_B);
    mcpwm_set_duty_type(MCPWM_UNIT_1,MCPWM_TIMER_1,MCPWM_GEN_A,MCPWM_DUTY_MODE_0);
    mcpwm_set_duty(MCPWM_UNIT_1,MCPWM_TIMER_1,MCPWM_GEN_A,-rightSpeed);
  }
}

void oledInit(void)
{
  Wire.begin(SDA_PIN, SCL_PIN);
  // OLED 初始化
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  display.setRotation(0);
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("DFRobot");
  display.setCursor(100, 22);
  display.setTextSize(1);
  display.println("v1.0");
  display.display();
  delay(3000);
}

int16_t parseZValueFromPoint(uint8_t* pointData) {
  // 点数据格式是 x1 x2 y1 y2 z1 z2 g1 g2，z值位于索引4和5的位置
  int16_t zValue = (pointData[5] << 8) | pointData[4];
  return zValue;
}

// 计算z值的平均值
int16_t calculateAverageZ(int16_t* values, int count) {
  if (count == 0) return 0;
  
  int32_t sum = 0;
  for (int i = 0; i < count; i++) {
    sum += values[i];
  }
  
  return (int16_t)(sum / count);
}

// 计算去掉最大值和最小值后的平均值
int16_t calculateTrimmedAverageZ(int16_t* values, int count) {
  if (count <= 2) {
    // 如果点数小于等于2，直接返回原始平均值
    return calculateAverageZ(values, count);
  }
  
  // 找出最大值和最小值
  int16_t maxValue = values[0];
  int16_t minValue = values[0];
  int32_t sum = values[0];
  
  for (int i = 1; i < count; i++) {
    sum += values[i];
    
    if (values[i] > maxValue) {
      maxValue = values[i];
    }
    if (values[i] < minValue) {
      minValue = values[i];
    }
  }
  
  // 减去最大值和最小值，然后计算平均值
  int32_t trimmedSum = sum - maxValue - minValue;
  int trimmedCount = count - 2;
  
  return (int16_t)(trimmedSum / trimmedCount);
}


// 计算指定区域的z值平均值
int16_t calculateAreaAverage(int16_t* values, int startPoint, int endPoint) {
  // 计算该区域在数组中的起始索引和结束索引
  int startIndex = startPoint - START_POINT;
  int endIndex = endPoint - START_POINT;
  
  // 计算该区域的点数
  int areaPoints = endIndex - startIndex + 1;
  
  // 创建临时数组存储该区域的z值
  int16_t areaValues[areaPoints];
  
  // 复制该区域的z值到临时数组
  for (int i = 0; i < areaPoints; i++) {
    areaValues[i] = values[startIndex + i];
  }
  
  // 计算该区域的平均值（使用去极值后的平均值） 
  return calculateAverageZ(areaValues, areaPoints);
  
}
// 在OLED上显示z值的平均值
// void displayAverageZ(int16_t averageZ, int pointCount) {
//   display.clearDisplay();
//   display.setTextSize(1);
//   display.setCursor(0, 0);
//   display.printf("Line %d: %d-%d", LINE_NUM, START_POINT, END_POINT);
  
//   display.setCursor(0, 16);
//   display.printf("Points: %d", pointCount);
  
//   display.setCursor(0, 32);
//   display.print("Avg Z = ");
//   display.print(averageZ);
//   display.println(" mm");
  
//   display.display();
// }
void displayAreaAverages(int16_t avg1, int16_t avg2, int16_t avg3) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.printf("Line %d: %d-%d", LINE_NUM, START_POINT, END_POINT);
  
  display.setCursor(0, 16);
  display.printf("Area1 (1-3): %d mm", avg1);
  
  display.setCursor(0, 32);
  display.printf("Area2 (30-31): %d mm", avg2);
  
  display.setCursor(0, 48);
  display.printf("Area3 (62-64): %d mm", avg3);
  
  display.display();
}

void setup() {
  Serial.begin(115200);
  wy6005.begin(921600);
  
  // 配置为单线输出模式：第4行，28点到46点
  bool configSuccess = wy6005.configSingleLineMode(LINE_NUM, START_POINT, END_POINT, true);
  #if DEBUG_ENABLE
  if (configSuccess) {
    Serial.printf("成功配置单线模式：Line %d, Points %d-%d\n", LINE_NUM, START_POINT, END_POINT);
    Serial.printf("共%d个点\n", TOTAL_POINTS);
    Serial.printf("一帧数据大小：%d字节\n", FRAME_SIZE);
    wy6005.saveConfig();
  } else {
    Serial.println("配置单线模式失败");
  }
  #endif
  //   
  mcpwm_init();
  oledInit();
  timerInit();          // 初始化定时器
  keyInit();            // 初始化按键检测模块
  
}
uint8_t serialByteCounter = 0;
typedef enum {
    STATE_FORWARD,    // 前进状态
    STATE_TURNING,    // 转向状态
    STATE_STOP,        // 停止状态
    STATE_BEHIND
  } RobotState;

  // 静态变量，用于跟踪状态和时间
  static RobotState currentState = STATE_FORWARD;
  static uint32_t stateStartTime = 0;
  static uint32_t currentTime = 0;
void loop() {
  // 处理按键事件
  handleKeyEvents();
  
  // 检查串口是否有数据
  while (Serial1.available()) {
    uint8_t c = Serial1.read();
    
    // 寻找帧同步序列: 0A 4F 4B 4A
    if (inSyncMode) {
      frameBuffer[frameIndex++] = c;
      
      // 当收到完整的一帧数据时处理
      if (frameIndex == FRAME_SIZE) {
        #if DEBUG_ENABLE
        Serial.println("收到完整一帧数据：");
        // 显示原始数据
        Serial.println("原始数据：");
        for (int i = 0; i < FRAME_SIZE; i++) {
          Serial.printf("%02X ", frameBuffer[i]);
          if ((i + 1) % 16 == 0) {
            Serial.println();
          }
        }
        Serial.println();
        #endif
        
        // 解析所有点的z值
        for (int i = 0; i < TOTAL_POINTS; i++) {
          // 计算当前点在帧中的起始位置
          int pointStartIndex = DATA_HEADER_SIZE + i * POINT_DATA_SIZE;
          // 解析z值
          zValues[i] = parseZValueFromPoint(&frameBuffer[pointStartIndex]);
          
          #if DEBUG_ENABLE
          // 在串口监视器显示每个点的z值
          Serial.printf("点%d Z值: %d mm\n", i + 1, zValues[i]);
          #endif
        }
        
        // 对z值进行中值滤波
        //medianFilter(zValues, TOTAL_POINTS, 1);
           // 计算三个区域的平均值
        rightArea = calculateAreaAverage(zValues, AREA1_START, AREA1_END)+9;
        midArea = calculateAreaAverage(zValues, AREA2_START, AREA2_END)+9;
        leftArea = calculateAreaAverage(zValues, AREA3_START, AREA3_END)+9;
        // 计算平均值
        //int16_t averageZ = calculateAverageZ(zValues, TOTAL_POINTS);
        
        #if DEBUG_ENABLE
        // 在串口监视器显示三个区域的平均值
        Serial.println("\n=====================================");
        Serial.printf("所有%d个点解析完成！\n", TOTAL_POINTS);
        Serial.printf("区域1 (1-3) 平均值: %d mm\n", rightArea);
        Serial.printf("区域2 (30-32) 平均值: %d mm\n", midArea);
        Serial.printf("区域3 (62-64) 平均值: %d mm\n", leftArea);
        Serial.println("=====================================");
        #endif
  
        // 在OLED上显示三个区域的平均值
        displayAreaAverages(rightArea, midArea, leftArea);
      
        frameIndex = 0;
        inSyncMode = false;
      }
    } 
    // 检测同步序列
    else if (frameIndex == 0 && c == 0x0A) {  // 'O'
      frameBuffer[frameIndex++] = c;
    } 
    else if (frameIndex == 1 && c == 0x4F) {  // 'K'
      frameBuffer[frameIndex++] = c;
    } 
    else if (frameIndex == 2 && c == 0x4B) {  // '\r'
      frameBuffer[frameIndex++] = c;
    } 
    else if (frameIndex == 3 && c == 0x0A) {  // '\n'
      frameBuffer[frameIndex++] = c;
      inSyncMode = true;  // 找到同步序列，开始收集整个帧的数据
    } 
    else {
      // 同步失败，重置索引
      frameIndex = 0;
    }
  }

  currentTime = millis();

  if (motorDriveState == MOTOR_DRIVE_ENABLED) {
    switch(currentState) {
      case STATE_FORWARD:
           if(midArea < 300 || rightArea < 200 || leftArea < 200)// 障碍物在正中间
           {
             if(midArea < 200 ||rightArea < 100 || leftArea < 100) // 当左右中都离障碍物比较近 后退
             {
               setSpeed(-40,-40);
               currentState = STATE_BEHIND;
               stateStartTime = currentTime;
             }
             else if((rightArea < 500 || leftArea > 500) )   //右离障碍物近 左转
             {
               setSpeed(-50,50);
               currentState = STATE_TURNING;
               stateStartTime = currentTime;
             }
             else if(leftArea < 500 || rightArea > 400)       //左离障碍物近 右转
             {
              setSpeed(50,-50);
               currentState = STATE_TURNING;
               stateStartTime = currentTime;
             }
             else                                             //执行
             {
              setSpeed(50,50);
             }
           }
           else if(rightArea < 150)//紧急转向
           {
               setSpeed(-60,60);
               currentState = STATE_TURNING;
               stateStartTime = currentTime;   
           }
           else if(leftArea < 150)
            {
               setSpeed(60,-60);
               currentState = STATE_TURNING;
               stateStartTime = currentTime;  
           }
           else 
           {
                setSpeed(60,60);
           }
        break;

      case STATE_TURNING:
      case STATE_BEHIND:
    
        if(currentTime - stateStartTime >= 45)
        {
          // 转向完成，恢复前进状态
          currentState = STATE_FORWARD;
        }
        // 保持当前转向速度，不做任何操作
        break;

      case STATE_STOP:
        // 停止状态的处理（如果需要）
        break;
    }
  } 
  else {
    // 电机驱动已禁用，确保电机停止
    setSpeed(0, 0);
  }
}
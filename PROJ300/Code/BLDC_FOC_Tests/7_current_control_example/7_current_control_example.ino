
/**
MKS ESP32 FOC; FOC电流控制例程 测试库：SimpleFOC 2.1.1 测试硬件：MKS ESP32 FOC V1.0
在串口窗口中输入：A+电流控制M0，B+电流控制M1，电流单位为A
可更改或用注释取消代码中设置的电压限制与电流限制
在使用自己的电机时，请一定记得修改默认极对数，即 BLDCMotor(7) 中的值，设置为自己的极对数数字
程序默认设置的供电电压为 12V,用其他电压供电请记得修改 voltage_power_supply , voltage_limit 变量中的值
默认PID针对的电机是YT2804 ，使用自己的电机需要修改PID参数，才能实现更好效果
*/

#include <SimpleFOC.h>

//电机实例
BLDCMotor motor0 = BLDCMotor(11);                        //根据选用电机的极对数修改此处的BLCDMotor()中的值
BLDCDriver3PWM driver0 = BLDCDriver3PWM(32,33,25,22);

//BLDCMotor motor1 = BLDCMotor(11);                        //同样修改此处BLCDMotor()中的值
//BLDCDriver3PWM driver1  = BLDCDriver3PWM(26,27,14,12);

//编码器实例
MagneticSensorI2C sensor0 = MagneticSensorI2C(AS5600_I2C);
TwoWire I2Czero = TwoWire(0);
//MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);
//TwoWire I2Cone = TwoWire(1);


// 在线电流检测实例
InlineCurrentSense current_sense0 = InlineCurrentSense(0.01, 50.0, 39, 36, -12345.0f);
//InlineCurrentSense current_sense1 = InlineCurrentSense(0.01, 50.0, 35, 34);

// commander通信实例
Commander command = Commander(Serial);
void domotor0(char* cmd){ command.motor(&motor0, cmd); }
//void domotor1(char* cmd){ command.motor(&motor1, cmd); }

void setup() {
  // 编码器设置
  I2Czero.begin(19,18, 400000UL); 
  //I2Cone.begin(23,5, 400000UL); 
  sensor0.init(&I2Czero);
  //sensor1.init(&I2Cone);
  motor0.linkSensor(&sensor0);
  //motor1.linkSensor(&sensor1);
  

  // 驱动器设置
  driver0.voltage_power_supply = 12;            //根据供电电压，修改此处voltage_power_supply的值
  driver0.init();
  motor0.linkDriver(&driver0);
  //driver1.voltage_power_supply = 12;            //同样修改此处voltage_power_supply的值
  //driver1.init();
  //motor1.linkDriver(&driver1);

  // 电流限制
    motor0.current_limit = 2;         //根据情况修改电压电流限制，也可注释取消此处代码
    //motor1.current_limit = 1;
  // 电压限制
    motor0.voltage_limit = 12;        //根据供电电压，修改此处voltage_limit的值
    //motor1.voltage_limit = 6;


  // 电流检测
  current_sense0.init();
  current_sense0.gain_b *= -1;
  current_sense0.gain_a *= -1;
  current_sense0.skip_align = true;
  motor0.linkCurrentSense(&current_sense0);
  // current sense init and linking
  //current_sense1.init();
  //current_sense1.gain_b *= -1;
  //current_sense1.gain_a *= -1;
//  current_sense1.skip_align = true;
  //motor1.linkCurrentSense(&current_sense1);

  // 控制环
  // 其他模式 TorqueControlType::voltage TorqueControlType::dc_current 
  motor0.torque_controller = TorqueControlType::foc_current; 
  motor0.controller = MotionControlType::torque;
  //motor1.torque_controller = TorqueControlType::foc_current; 
  //motor1.controller = MotionControlType::torque;

  // FOC电流控制PID参数
   motor0.PID_current_q.P = 5;                      //修改合适的PID参数以实现更好的效果
   motor0.PID_current_q.I= 800;                     //电机出现抖动、转速不稳定的情况，很有可能就是PID参数没调到合适的
   motor0.PID_current_d.P= 5;
   motor0.PID_current_d.I = 800;
   motor0.LPF_current_q.Tf = 0.002; // 1ms default
   motor0.LPF_current_d.Tf = 0.002; // 1ms default

   //motor1.PID_current_q.P = 2;
   //motor1.PID_current_q.I= 800;
   //motor1.PID_current_d.P= 2;
   //motor1.PID_current_d.I = 800;
   //motor1.LPF_current_q.Tf = 0.002; // 1ms default
   //motor1.LPF_current_d.Tf = 0.002; // 1ms default

    // 速度环PID参数
    motor0.PID_velocity.P = 0.3;
    motor0.PID_velocity.I = 20;
    motor0.PID_velocity.D = 0;

    //motor1.PID_velocity.P = 0.1;
    //motor1.PID_velocity.I = 1;
    //motor1.PID_velocity.D = 0;
    // default voltage_power_supply
  
    // 速度限制
    motor0.velocity_limit = 40;
    //motor1.velocity_limit = 40;


  // monitor接口设置
  Serial.begin(115200);
  // comment out if not needed
  motor0.useMonitoring(Serial);
  //motor1.useMonitoring(Serial);

  // monitor相关设置
  motor0.monitor_downsample = 0;
  motor0.monitor_variables = _MON_TARGET | _MON_VEL | _MON_ANGLE | _MON_CURR_Q;
  //motor1.monitor_downsample = 0;
  //motor1.monitor_variables = _MON_TARGET | _MON_VEL | _MON_ANGLE | _MON_CURR_Q;
  


  //电机初始化
  motor0.init();
  // align encoder and start FOC
  motor0.initFOC(); 
  
  //motor1.init();
  // align encoder and start FOC
  //motor1.initFOC(); 

  // 初始目标值
  motor0.target = 0.00;
  //motor1.target = 0.05;

  // 映射电机到commander
  command.add('A', domotor0, "motor 0");
  //command.add('B', domotor1, "motor 2");

  Serial.println(F("Double motor sketch ready."));
  
  _delay(1000);
}


void loop() {
  // iterative setting FOC phase voltage
  motor0.loopFOC();
  //motor1.loopFOC();

  // iterative function setting the outter loop target
  motor0.move();
  //motor1.move();

  // user communication
  command.run();
  motor0.monitor();
  //motor1.monitor();
}

#include <Arduino.h>
#include <WiFi.h>

#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/float32.h>
#include <sensor_msgs/msg/imu.h>

#include "GY521.h"


#include <uxr/client/profile/transport/custom/custom_transport.h>

extern "C" {
bool platformio_transport_open(struct uxrCustomTransport * transport);
bool platformio_transport_close(struct uxrCustomTransport * transport);
size_t platformio_transport_write(
    struct uxrCustomTransport * transport,
    const uint8_t * buf,
    size_t len,
    uint8_t * errcode);

size_t platformio_transport_read(
    struct uxrCustomTransport * transport,
    uint8_t * buf,
    size_t len,
    int timeout,
    uint8_t * errcode);
}

//=========================
// WiFi AP
//=========================

const char *ap_ssid = "ESP32_microROS";
const char *ap_password = "12345678password";

IPAddress agent_ip(192,168,4,2);
size_t agent_port = 8888;

//=========================
// Motor
//=========================
// --- MOTOR 1 e 2 (Driver 1) ---
#define M1_IN1 13
#define M1_IN2 12
#define M2_IN3 27
#define M2_IN4 26

// --- MOTOR 3 e 4 (Driver 2) ---
#define M3_IN1 14
#define M3_IN2 32
#define M4_IN3 33
#define M4_IN4 25


#define PWM_CHANNEL     0
#define PWM_FREQ        5000
#define PWM_RESOLUTION  8

int velocidade_pwm = 0;
GY521 sensor(0x68);


//=========================
// micro-ROS
//=========================

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rclc_executor_t executor;

rcl_timer_t timer_motor;
rcl_timer_t timer_vel;
// rcl_timer_t timer_posicaox;
// rcl_timer_t timer_posicaoy;

rcl_timer_t timer_imu;

rcl_publisher_t pub_motor;
rcl_publisher_t pub_vel;

// rcl_publisher_t pub_posicaox;
// rcl_publisher_t pub_posicaoy;

rcl_publisher_t pub_imu;

std_msgs__msg__Int32 msg_motor;
std_msgs__msg__Int32 msg_vel;
// std_msgs__msg__Float32 msg_posicaox;
// std_msgs__msg__Float32 msg_posicaoy;

sensor_msgs__msg__Imu msg_imu;

double theta = 0.0;
unsigned long last_time = 0;
const double min_angular_velocity = 0.01; // Filtro de ruído mínimo


//=========================

#define RCCHECK(fn)                         \
{                                           \
    rcl_ret_t rc = fn;                      \
    if(rc != RCL_RET_OK){                   \
        error_loop();                       \
    }                                       \
}

#define RCSOFTCHECK(fn)                     \
{                                           \
    rcl_ret_t rc = fn;                      \
    (void)rc;                               \
}

void error_loop()
{
    while(true)
    {
        delay(100);
    }
}



//=========================
// Motor
//=========================

void moverFrente()
{
   // Motor A (M1_IN1/IN2) e Motor B (IN3/IN4)
  analogWrite(M1_IN1, velocidade_pwm); digitalWrite(M1_IN2, LOW);
  analogWrite(M2_IN3, velocidade_pwm); digitalWrite(M2_IN4, LOW);
  analogWrite(M3_IN1, velocidade_pwm); digitalWrite(M3_IN2, LOW);
  analogWrite(M4_IN3, velocidade_pwm); digitalWrite(M4_IN4, LOW);
  
}

void moverTras()
{   
  analogWrite(M1_IN1, LOW); digitalWrite(M1_IN2, velocidade_pwm);
  analogWrite(M2_IN3, LOW); digitalWrite(M2_IN4, velocidade_pwm);
  analogWrite(M3_IN1, LOW); digitalWrite(M3_IN2, velocidade_pwm);
  analogWrite(M4_IN3, LOW); digitalWrite(M4_IN4, velocidade_pwm);
  
}

void pararMotores()
{
  analogWrite(M1_IN1, LOW); digitalWrite(M1_IN2, LOW );
  analogWrite(M2_IN3, LOW); digitalWrite(M2_IN4, LOW );
  analogWrite(M3_IN1, LOW); digitalWrite(M3_IN2, LOW );
  analogWrite(M4_IN3, LOW); digitalWrite(M4_IN4, LOW );
}

void direitaMotor(){
  analogWrite(M1_IN1, LOW); digitalWrite(M1_IN2, LOW);
  analogWrite(M2_IN3, LOW); digitalWrite(M2_IN4, LOW);
  analogWrite(M3_IN1, LOW); digitalWrite(M3_IN2, LOW);
  analogWrite(M4_IN3, LOW); digitalWrite(M4_IN4, velocidade_pwm);
  
}

void esquerdaMotor(){
  analogWrite(M1_IN1, LOW); digitalWrite(M1_IN2, LOW);
  analogWrite(M2_IN3, LOW); digitalWrite(M2_IN4, LOW);
  analogWrite(M3_IN1, LOW); digitalWrite(M3_IN2, LOW);
  analogWrite(M4_IN3, velocidade_pwm); digitalWrite(M4_IN4, LOW);
}

// unsigned long ultimaTroca = 0;

//=========================
// Timer motor
//=========================

void timer_motor_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);

    if(timer == NULL)
        return;

    // unsigned long agora = millis();

    switch (msg_motor.data)
{
    case 1:
        moverFrente();
        break;

    case -1:
        moverTras();
        break;

    case 2:
        direitaMotor();
        break;

    case-2:
        esquerdaMotor();
        break;

    default:
        pararMotores();
        break;
}
    RCSOFTCHECK(rcl_publish(&pub_motor,&msg_motor,NULL));
}

//=========================
// Timer velocidade_pwm
//=========================

void timer_vel_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);

    if(timer==NULL)
        return;

    msg_vel.data = velocidade_pwm;

    RCSOFTCHECK(rcl_publish(&pub_vel,&msg_vel,NULL));
}

void timer_imu_callback(rcl_timer_t *timer, int64_t last_call_time){
    RCLC_UNUSED(last_call_time);

    if(timer==NULL)
        return;

        // Cálculo do dt (tempo decorrido)
    unsigned long now = millis();
    double dt = (now - last_time) / 1000.0;
    if (last_time == 0) dt = 0.0;
    last_time = now;

    // 1. Ler os dados do sensor físico
    double gx = sensor.getGyroX(); 
    double gy = sensor.getGyroY(); 
    double gz = sensor.getGyroZ(); 
    double ax = sensor.getAccelX();
    double ay = sensor.getAccelY();
    double az = sensor.getAccelZ();

    

    // 2. Lógica de Integração Euler -> Quatérnio (Do seu código original)
    if (fabs(gz) > min_angular_velocity) {
        theta += gz * dt;
    }

    // 3. Preencher a mensagem do micro-ROS
    int64_t time_ns = rmw_uros_epoch_nanos();
    msg_imu.header.stamp.sec = time_ns / 1000000000LL;
    msg_imu.header.stamp.nanosec = time_ns % 1000000000LL;

    msg_imu.angular_velocity.x = gx;
    msg_imu.angular_velocity.y = gy;
    msg_imu.angular_velocity.z = gz;

    msg_imu.linear_acceleration.x = ax;
    msg_imu.linear_acceleration.y = ay;
    msg_imu.linear_acceleration.z = az;

    // Conversão de theta para Quatérnio Z/W (Orientação Yaw)
    msg_imu.orientation.x = 0.0;
    msg_imu.orientation.y = 0.0;
    msg_imu.orientation.z = sin(theta / 2.0);
    msg_imu.orientation.w = cos(theta / 2.0);

    // 4. Publicar
    
    RCSOFTCHECK(rcl_publish(&pub_imu,&msg_imu,NULL));

}


// void timer_posx_callback(rcl_timer_t *timer, int64_t last_call_time)
// {

//     RCLC_UNUSED(last_call_time);

//     if(timer==NULL)
//         return;
//     sensor.read();
    

//     msg_posicaox.data = sensor.getAngleX();

//     RCSOFTCHECK(rcl_publish(&pub_posicaox,&msg_posicaox,NULL));

// }

// void timer_posy_callback(rcl_timer_t *timer, int64_t last_call_time)
// {

//     RCLC_UNUSED(last_call_time);

//     if(timer==NULL)
//         return;
//     sensor.read();
    

//     msg_posicaoy.data = sensor.getAngleY();

//     RCSOFTCHECK(rcl_publish(&pub_posicaoy,&msg_posicaoy,NULL));

// }
//=========================
// Setup
//=========================

void setup()
{
    Serial.begin(115200);

    delay(3000);

    WiFi.softAP(ap_ssid,ap_password);

    delay(2000);

    pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
    pinMode(M2_IN3, OUTPUT); pinMode(M2_IN4, OUTPUT);
    pinMode(M3_IN1, OUTPUT); pinMode(M3_IN2, OUTPUT);
    pinMode(M4_IN3, OUTPUT); pinMode(M4_IN4, OUTPUT);

    ledcSetup(PWM_CHANNEL,PWM_FREQ,PWM_RESOLUTION);
    // ledcAttachPin(ENA,PWM_CHANNEL);

    static micro_ros_agent_locator locator;

    locator.address = agent_ip;
    locator.port = agent_port;

    Wire.begin();

    delay(100);
    while (sensor.wakeup() == false)
    {
        Serial.print(millis());
        Serial.println("\tCould not connect to GY521: please check the GY521 address (0x68/0x69)");
        delay(1000);
    }
    sensor.setAccelSensitivity(2);  //  8g
    sensor.setGyroSensitivity(1);   //  500 degrees/s

    sensor.setThrottle();
    Serial.println("start...");

    //  set calibration values from calibration sketch.
    sensor.axe = 0.574;
    sensor.aye = -0.002;
    sensor.aze = -1.043;
    sensor.gxe = 10.702;
    sensor.gye = -6.436;
    sensor.gze = -0.676;

    rmw_uros_set_custom_transport(
        false,
        (void*)&locator,
        platformio_transport_open,
        platformio_transport_close,
        platformio_transport_write,
        platformio_transport_read
    );

    allocator = rcl_get_default_allocator();

    while(rclc_support_init(&support,0,NULL,&allocator)!=RCL_RET_OK)
    {
        Serial.println("Tentando conectar ao Agent...");
        delay(1000);
    }

    Serial.println("Agent conectado!");

    RCCHECK(rclc_node_init_default(
        &node,
        "esp32_node",
        "",
        &support));

    RCCHECK(rclc_publisher_init_default(
        &pub_motor,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Int32),
        "esp32/motor_state"));

    RCCHECK(rclc_publisher_init_default(
        &pub_vel,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Int32),
        "esp32/robot_vel"));

        // RCCHECK(rclc_publisher_init_default(
        // &pub_posicaox,
        // &node,
        // ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Float32),
        // "esp32/robot_posicaox"));


        // RCCHECK(rclc_publisher_init_default(
        // &pub_posicaoy,
        // &node,
        // ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,Float32),
        // "esp32/robot_posicaoy"));

        RCCHECK(rclc_publisher_init_default(
        &pub_imu,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,Imu),
        "esp32/imu"));

    RCCHECK(rclc_timer_init_default(
        &timer_motor,
        &support,
        RCL_MS_TO_NS(100),
        timer_motor_callback));

    RCCHECK(rclc_timer_init_default(
        &timer_vel,
        &support,
        RCL_MS_TO_NS(500),
        timer_vel_callback));

    //  RCCHECK(rclc_timer_init_default(
    //     &timer_posicaox,
    //     &support,
    //     RCL_MS_TO_NS(750),
    //     timer_posx_callback));
    
    //  RCCHECK(rclc_timer_init_default(
    //     &timer_posicaoy,
    //     &support,
    //     RCL_MS_TO_NS(750),
    //     timer_posy_callback));

        RCCHECK(rclc_timer_init_default(
        &timer_imu,
        &support,
        RCL_MS_TO_NS(750),
        timer_imu_callback));


    RCCHECK(rclc_executor_init(
        &executor,
        &support.context,
        3,
        &allocator));

    RCCHECK(rclc_executor_add_timer(
        &executor,
        &timer_motor));

    RCCHECK(rclc_executor_add_timer(
        &executor,
        &timer_vel));

    // RCCHECK(rclc_executor_add_timer(
    //     &executor,
    //     &timer_posicaox));

    // RCCHECK(rclc_executor_add_timer(
    //     &executor,
    //     &timer_posicaoy));

    RCCHECK(rclc_executor_add_timer(
        &executor,
        &timer_imu));


    msg_motor.data = 0;
    msg_vel.data = velocidade_pwm;
    // msg_posicaox.data = 0;
    // msg_posicaoy.data = 0;
    
    msg_imu.angular_velocity.x = 0;
    msg_imu.angular_velocity.y = 0;
    msg_imu.angular_velocity.z = 0;

    msg_imu.linear_acceleration.x = 0;
    msg_imu.linear_acceleration.y = 0;
    msg_imu.linear_acceleration.z = 0;

    // Conversão de theta para Quatérnio Z/W (Orientação Yaw)
    msg_imu.orientation.x = 0.0;
    msg_imu.orientation.y = 0.0;
    msg_imu.orientation.z = 0.0;
    msg_imu.orientation.w = 0.0;

    Serial.println("micro-ROS iniciado.");
}

//=========================
// Loop
//=========================

void loop()
{
    rclc_executor_spin_some(&executor,RCL_MS_TO_NS(10));
    delay(10);
}
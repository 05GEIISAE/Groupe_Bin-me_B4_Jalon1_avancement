#include <Arduino.h>
#include "Pins.h"
#include "mode.h"



#include "Command.h"
#include "BalanceCar.h"
#include "Rgb.h"
#include "Ultrasonic.h"
#include "voltage.h"
#include "EnableInterrupt.h"

// ==========================================
// CONSTANTES
// ==========================================

// Temps
const unsigned long STOP_TIMEOUT = 1000;
const unsigned long START_TIMEOUT = 2000;
const unsigned long SERIAL_INTERVAL = 100;
const unsigned long RGB_INTERVAL = 100;
const unsigned long STARTUP_DELAY = 2000;

// Vitesses
const int SPEED_FOLLOW = 20;
const int SPEED_BLUETOOTH = 80;
const int SPEED_IRREMOTE = 80;
const int SPEED_DEFAULT = 40;

const int TURN_FOLLOW = 50;
const int TURN_BLUETOOTH = 80;
const int TURN_IRREMOTE = 80;
const int TURN_DEFAULT = 50;

// LED
const int RGB_BRIGHTNESS_STEP = 25;
const int RGB_DEFAULT_BRIGHTNESS = 50;

// ==========================================
// VARIABLES GLOBALES
// ==========================================

unsigned long start_prev_time = 0;

// ==========================================
// GESTION DES MODES
// ==========================================

void functionMode()
{
 switch (function_mode)
 {
   case IDLE:
     break;

   case IRREMOTE:
     break;

   case OBSTACLE:
     obstacleAvoidanceMode();
     break;

   case FOLLOW:
     followMode();
     break;

   case BLUETOOTH:
     break;

   case FOLLOW2:
     followMode2();
     break;

   default:
     break;
 }
}

// ==========================================
// GESTION DES MOUVEMENTS
// ==========================================

void setMotionState()
{
 switch (motion_mode)
 {
   case FORWARD:

     switch (function_mode)
     {
       case FOLLOW:
       case FOLLOW2:
         setting_car_speed = SPEED_FOLLOW;
         setting_turn_speed = 0;
         break;

       case BLUETOOTH:
         setting_car_speed = SPEED_BLUETOOTH;
         break;

       case IRREMOTE:
         setting_car_speed = SPEED_IRREMOTE;
         setting_turn_speed = 0;
         break;

       default:
         setting_car_speed = SPEED_DEFAULT;
         setting_turn_speed = 0;
         break;
     }
     break;

   case BACKWARD:

     switch (function_mode)
     {
       case FOLLOW:
       case FOLLOW2:
         setting_car_speed = -SPEED_FOLLOW;
         setting_turn_speed = 0;
         break;

       case BLUETOOTH:
         setting_car_speed = -SPEED_BLUETOOTH;
         break;

       case IRREMOTE:
         setting_car_speed = -SPEED_IRREMOTE;
         setting_turn_speed = 0;
         break;

       default:
         setting_car_speed = -SPEED_DEFAULT;
         setting_turn_speed = 0;
         break;
     }
     break;

   case TURNLEFT:

     switch (function_mode)
     {
       case FOLLOW:
       case FOLLOW2:
         setting_car_speed = 0;
         setting_turn_speed = TURN_FOLLOW;
         break;

       case BLUETOOTH:
         setting_turn_speed = TURN_BLUETOOTH;
         break;

       case IRREMOTE:
         setting_car_speed = 0;
         setting_turn_speed = TURN_IRREMOTE;
         break;

       default:
         setting_car_speed = 0;
         setting_turn_speed = TURN_DEFAULT;
         break;
     }
     break;

   case TURNRIGHT:

     switch (function_mode)
     {
       case FOLLOW:
       case FOLLOW2:
         setting_car_speed = 0;
         setting_turn_speed = -TURN_FOLLOW;
         break;

       case BLUETOOTH:
         setting_turn_speed = -TURN_BLUETOOTH;
         break;

       case IRREMOTE:
         setting_car_speed = 0;
         setting_turn_speed = -TURN_IRREMOTE;
         break;

       default:
         setting_car_speed = 0;
         setting_turn_speed = -TURN_DEFAULT;
         break;
     }
     break;

   case STANDBY:
     setting_car_speed = 0;
     setting_turn_speed = 0;
     break;

   case STOP:

     if (millis() - start_prev_time > STOP_TIMEOUT)
     {
       function_mode = IDLE;

       if (balance_angle_min <= kalmanfilter_angle &&
           kalmanfilter_angle <= balance_angle_max)
       {
         motion_mode = STANDBY;
         rgb.lightOff();
       }
     }
     break;

   case START:

     if (millis() - start_prev_time > START_TIMEOUT)
     {
       if (balance_angle_min <= kalmanfilter_angle &&
           kalmanfilter_angle <= balance_angle_max)
       {
         car_speed_integeral = 0;
         setting_car_speed = 0;
         motion_mode = STANDBY;
         rgb.lightOff();
       }
       else
       {
         motion_mode = STOP;
         carStop();
         rgb.brightRedColor();
       }
     }
     break;

   default:
     break;
 }
}

// ==========================================
// GESTION DES COMMANDES
// ==========================================

void keyEventHandle()
{
 if (key_value == '\0')
   return;

 key_flag = key_value;

 switch (key_value)
 {
   case 's':
     rgb.lightOff();
     motion_mode = STANDBY;
     break;

   case 'f':
     rgb.flashBlueColorFront();
     motion_mode = FORWARD;
     break;

   case 'b':
     rgb.flashBlueColorback();
     motion_mode = BACKWARD;
     break;

   case 'l':
     rgb.flashBlueColorLeft();
     motion_mode = TURNLEFT;
     break;

   case 'i':
     rgb.flashBlueColorRight();
     motion_mode = TURNRIGHT;
     break;

   case '1':
     function_mode = FOLLOW;
     follow_flag = 0;
     follow_prev_time = millis();
     break;

   case '2':
     function_mode = OBSTACLE;
     obstacle_avoidance_flag = 0;
     obstacle_avoidance_prev_time = millis();
     break;

   case '3':

     rgb.flag++;

     if (rgb.flag > 6)
       rgb.flag = 1;

     switch (rgb.flag)
     {
       case 1:
         rgb.theaterChaseRainbow(50);
         break;

       case 2:
         rgb.rainbowCycle(20);
         break;

       case 3:
         rgb.theaterChase(127, 127, 127, 50);
         break;

       case 4:
         rgb.rainbow(20);
         break;

       case 5:
         rgb.whiteOverRainbow(20, 30, 4);
         break;

       case 6:
         rgb.rainbowFade2White(3, 50, 50);
         break;

       default:
         break;
     }
     break;

   case '4':
     function_mode = IDLE;
     motion_mode = STOP;

     carBack(110);

     delay((kalmanfilter_angle - 30) *
           (kalmanfilter_angle - 30) / 8);

     carStop();

     start_prev_time = millis();
     rgb.brightRedColor();
     break;

   case '5':

     if (millis() - start_prev_time > 500 &&
         kalmanfilter_angle >= balance_angle_min)
     {
       start_prev_time = millis();
     }

     motion_mode = START;
     break;

   case '6':
     rgb.brightness = RGB_DEFAULT_BRIGHTNESS;
     rgb.setBrightness(rgb.brightness);
     rgb.show();
     break;

   case '7':
     rgb.brightRedColor();
     rgb.brightness -= RGB_BRIGHTNESS_STEP;

     if (rgb.brightness <= 0)
       rgb.brightness = 0;

     rgb.setBrightness(rgb.brightness);
     rgb.show();
     break;

   case '8':
     rgb.brightRedColor();
     rgb.brightness += RGB_BRIGHTNESS_STEP;

     if (rgb.brightness >= 255)
       rgb.brightness = 255;

     rgb.setBrightness(rgb.brightness);
     rgb.show();
     break;

   case '9':
     rgb.brightness = 0;
     rgb.setBrightness(rgb.brightness);
     rgb.show();
     break;

   case '0':
     function_mode = FOLLOW2;
     follow_flag = 0;
     follow_prev_time = millis();
     break;

   default:
     break;
 }

 if (key_flag == key_value)
 {
   key_value = '\0';
 }
}

// ==========================================
// INITIALISATION
// ==========================================

void setup()
{
 Serial.begin(9600);

 ultrasonicInit();
 keyInit();
 rgb.initialize();
 voltageInit();

 start_prev_time = millis();

 carInitialize();
}

// ==========================================
// BOUCLE PRINCIPALE
// ==========================================

void loop()
{
 static unsigned long print_time = 0;
 static unsigned long start_time = 0;
 static bool startup_command_sent = false;

 getKeyValue();
 getBluetoothData();

 keyEventHandle();

 getDistance();
 voltageMeasure();

 setMotionState();
 functionMode();

 checkObstacle();

 rgb.blink(RGB_INTERVAL);

 // Affichage de l'angle toutes les 100 ms
 if (millis() - print_time >= SERIAL_INTERVAL)
 {
   print_time = millis();
   Serial.println(kalmanfilter.angle);
 }

 // Arrêt initial du robot
 if (millis() - start_time < 10)
 {
   function_mode = IDLE;
   motion_mode = STOP;
   carStop();
 }

 // Démarrage automatique après 2 secondes
 if (!startup_command_sent &&
     millis() - start_time >= STARTUP_DELAY)
 {
   key_value = '5';
   startup_command_sent = true;
 }
}

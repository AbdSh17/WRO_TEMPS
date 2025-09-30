/*
Code Descreption: 
Main WRO_Car code (Adafruit MPU6050 version)

Code_Purpose:
The main one, what do you think it's purpose (:, do fries ?? ofc move the car

Game Mat Size:
🧩 Game Mat Size: 3000 mm × 3000 mm
wroindia.org

📏 Allowed Tolerance: ± 5 mm in each direction

⬆️ Table Height/Borders: Built with 50 mm high borders to contain the mat 

CAR: 
30x20x30


The vehicle must be oriented so that the two wheels on the front axle (the judges must
ask the team in advance which is axle is a front one) are located closer to the next
corner section in the round driving direction whereas other two wheels are located
closer to the corner section in opposite direction.

The vehicle is then switched on. Only one switch is allowed to switch the vehicle on

After vehicle is switched on, the vehicle should then be in a waiting state. Waiting for a
Start button to be pressed.

===== Round End =====
1- The round timer expires.
2- 

============= In Open Challenge rounds =============
Corridor width can be either 600 mm (narrow) or 1000 mm (wide), ±100 mm tolerance 
====================================================



============= In Obstacle Challenge rounds =============
Corridor width is fixed at 1000 mm, ±10 mm tolerance 
where parking lot and ovsacles are placed

The starting direction in which the car must drive on the track (clockwise or counter clockwise)
will vary in different challenge rounds
The track consists of eight sections: four corner sections and four straightforward sections

Every straightforward section is divided into 6 zones. Six internal zones within the section are
for starting position of the car. 4 T-intersections and 2 X-intersections are used to position the
traffic signs

parking lot: 
width - 20 cm fixed, Length: 1.5 *  length of the robot
The parking lot is limited by two wood elements with 20 cm x 2 cm x 10 cm in magenta
The car might start from the starting lot (extra points) or in the middle zone
The colour of the parking lot limitation is magenta / RGB (255, 0, 255).

Traffic Sign:
height: 50 mm
The colour of the red traffic signs is RGB (238, 39, 55).
The colour of the green traffic signs is RGB (68, 214, 44)
Every parking lot limitation is a rectangular parallelepiped with dimensions 200x20x100
mm.
The diameter of the circle is 85 mm.

Depending on the randomization process before every round there could be up to 7 red
parallelepipeds and up to 7 green parallelepipeds

=================================================================
*/

/*
▶️ Red = Pass from the left side.
▶️ Green = Pass from the right side.
*/

#include "camera_detect.h"
#include "ultrasonic.h"
#include "imu.h"
#include "servo_motor.h"

#define GREEN_OBJECT 'G'
#define RED_OBJECT 'R'
#define NONE_OBJECT 'N'

#define LEFT_OBJECT 'L'
#define RIGHT_OBJECT 'R'
#define CENTER_OBJECT 'C'

// ======== IMU ========
sensors_event_t a, g, temp;
float turn_angle = 0;
unsigned long last_time = 0;
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 imu;
// ======== IMU ========

const int MAX_DISTANCE_FROM_WALL_FORWARD = 95;
const int MAX_DISTANCE_FROM_WALL_LEFT = 60;
const int MAX_DISTANCE_FROM_WALL_RIGHT = 60;
const int MIN_DISTANCE_FROM_WALL_LEFT = 30;
const int MIN_DISTANCE_FROM_WALL_RIGHT = 30;
const int MAX_DISTANCE_FROM_OBJECT = 20;

// ======================= Correctness Vars =======================
const int CORRECTNESS_CHECK_TIME = 0.5 * 1000;
const int MAX_CORRECTNESS_COUNT = 1;
int Correctness_check_count = 0;
const int MAX_DISTANCE_TO_BACK = 0;
unsigned long correctness_time;
bool correctness_flag = false;
bool disable_correctness = false;
float correctness_distance = 0.0;
int current_distance;
// ======================= Correctness Vars =======================

// ======================= UltraSonic Vars =======================

#define MAX_DIFF_BETWEEN_SIDES 100
#define NO_OBJECT 0
#define OBJECT_DETECTED 1
#define OBJECT_AVOIDED 2

#define RIGHT_OBJECT_DETECTED 0
#define LEFT_OBJECT_DETECTED 1  


int detect_object_state = NO_OBJECT;
unsigned long detect_object_time;
float object_detection_distance;
float us_turn_distance_before;
float us_turn_distance_after;
int detect_object_direction;
// ======================= UltraSonic Vars =======================


int base_angle = CENTER_RIGHT_ANGLE; 

float gyro_bias_z_dps = 0.0;  // deg/s
float turn_angle_deg  = 0.0;  // deg
unsigned long last_ms = 0;


unsigned long startTime;

int old_angle;
void setup() {

  Serial.begin(9600);

  
  ultrasonic_setup();
  servo_setup(&old_angle);
  IMU_setup(imu, &gyro_bias_z_dps, &last_ms);
  motor_setup();

  startTime = millis();
  correctness_time = startTime;
  detect_object_time = startTime;

}

/*
Outputs:
Servo Motor: Go angle
Motor: Move
*/



/*
R/G/N
area (NUMBER OF PXELS)
direction (L/R/C)
difference

IMU: 
Z



Inputs:
Camera: color, area, direction, difference    
IMU: tunr_angle
Ultrasonic: rd, ld, fd
Motor_encoder: distance moved
*/ 

#define RIGHT_TURN 'R'
#define LEFT_TURN 'L'
#define PENDING_TURN 'N'

int current_angle = base_angle;

int old_angle_temp = old_angle;

#define forward_lap 0
#define doing_lap 1

int lap_stat = 0;
unsigned long lap_time;
int us_no_wall_count = 0;
float lap_distance;
const int MAX_TURN_LAP_TIME = 4 * 10000;
const int MAX_NO_WALL_DISTANCE = 120; // CM


void loop() {
  // if (Serial.available() > 0)
  // {
  //   int angle = Serial.parseInt();

  //   move_for_angle(&old_angle, angle, 220);
  //   // set_servo_angle(angle);


  //   while (Serial.available() > 0) {
  //     Serial.read();
  //   }
    
  //   Serial.println("Enter next angle:");

  // }



  

  // delay(200000);
  

  // ============================== IMU Inputs ==============================
  sensors_event_t a, g, temp;
  imu.getEvent(&a, &g, &temp);

  unsigned long now = millis();
  float dt = (now - last_ms) / 1000.0;   // seconds
  last_ms = now;

  float z_dps = g.gyro.z * 57.2958;      // deg/s
  float z_corr = z_dps - gyro_bias_z_dps;

  turn_angle_deg += z_corr * dt;         // integrate yaw
  // Serial.println(turn_angle_deg, 2);
  // ============================== IMU Inputs ==============================
  // avoid_forward_object_us(turn_angle_deg);
  // correct_position(turn_angle_deg);

  float right_us = get_ultrasonic_output(trig_pins[RIGHT_US], echo_pins[RIGHT_US]);
  float left_us = get_ultrasonic_output(trig_pins[LEFT_US], echo_pins[LEFT_US]);
  turn(determine_turning_type(right_us, left_us));

/*
  if (get_ultrasonic_output(trig_pins[LEFT_US], echo_pins[LEFT_US]) > MAX_NO_WALL_DISTANCE && lap_stat == forward_lap)
  {
    us_no_wall_count++;
    if (us_no_wall_count >= MAX_NO_WALL_COUNT)
    {
      lap_distance = get_distance();
      lap_stat = doing_lap;
      move_for_angle(&old_angle, LAP_TURN_ANGLE, OBJECT_DETECTION_SPEED);
      lap_time = millis();
      us_no_wall_count = 0;
    }
  }

  else if (lap_stat == doing_lap && millis() - lap_time > 500)
  {
  if 
   (abs(turn_angle_deg - 0)   < FORWARD_ANGLE_DIFFERENCE ||
    abs(turn_angle_deg - 90)  < FORWARD_ANGLE_DIFFERENCE ||
    abs(turn_angle_deg - 180) < FORWARD_ANGLE_DIFFERENCE ||
    abs(turn_angle_deg - 270) < FORWARD_ANGLE_DIFFERENCE ||
    abs(turn_angle_deg + 90)  < FORWARD_ANGLE_DIFFERENCE ||
    abs(turn_angle_deg + 180) < FORWARD_ANGLE_DIFFERENCE ||
    abs(turn_angle_deg + 270) < FORWARD_ANGLE_DIFFERENCE ||
    get_distance() - lap_distance > MAX_LAP_DISTANCE ||
    millis() - lap_time > MAX_TURN_LAP_TIME)
    {
      lap_stat = forward_lap;
      move_for_angle(&old_angle, CENTER_LEFT_ANGLE, OBJECT_DETECTION_SPEED);
    }
  }
*/

  delay(10);


  // // All IMU inputs
  // float imu_ax = a.acceleration.x / 9.81; // in g
  // float imu_ay = a.acceleration.y / 9.81;
  // float imu_az = a.acceleration.z / 9.81;

  // float imu_gx = g.gyro.x * 57.2958; // convert rad/s to °deg/s 
  // float imu_gy = g.gyro.y * 57.2958;
  // float imu_gz = g.gyro.z * 57.2958;
  // ============================== IMU Inputs ==============================




  // delay(200000);

  // if(get_ultrasonic_output(trig_pins[FRONT_US],echo_pins[FRONT_US]) <= 45 ){
  // delay(100);
  // move_for_angle(&current_angle, 0, 150); // left 
  // delay(1500);
  // move_for_angle(&current_angle, 80, 150); // right 
  // delay(1500);
  // move_for_angle(&current_angle, 20, 150); // left 
  // delay(100);
  // move_for_angle(&current_angle, CENTER_LEFT_ANGLE, 200); // right 
  // }




  // // ============================== Camera Inputs ==============================
  // String object = get_object();
  // int firstColon = object.indexOf(':');
  // int secondColon = object.indexOf(':', firstColon + 1);
  // int thirdColon = object.indexOf(':', secondColon + 1);

  // char object_color = object.charAt(0); // R/G/N
  // int object_area = object.substring(firstColon + 1, secondColon).toInt(); // Number of pixels
  // char object_direction = object.charAt(secondColon + 1); // L/R/C
  // int object_difference = object.substring(thirdColon + 1).toInt(); // Differenec from center 
  // // ============================== Camera Inputs ==============================


  // // ============================== Ultrasonic Inputs ==============================
  // /*
  //   #define LEFT_US 2
  //   #define RIGHT_US 0
    // #define FRONT_US 1
  // */

  // float rd_ultrasonic = get_ultrasonic_output(trig_pins[RIGHT_US], echo_pins[RIGHT_US]);
  // float ld_ultrasonic = get_ultrasonic_output(trig_pins[LEFT_US], echo_pins[LEFT_US]);
  // float fd_ultrasonic = get_ultrasonic_output(trig_pins[FRONT_US], echo_pins[FRONT_US]);
  // Serial.println(fd_ultrasonic);
  // // ============================== Ultrasonic Inputs ==============================

  // // ============================== Motor Inputs ==============================
  // float total_distance = get_distance();
  // // ============================== Motor Inputs ==============================

  // print_inputs(object_color, object_area, object_direction, object_difference, turn_angle, rd_ultrasonic, ld_ultrasonic, fd_ultrasonic, total_distance);
  
  // delay(1000);
}

/*

  

*/

/*
#define GREEN_OBJECT 'G'
#define RED_OBJECT 'R'
#define NONE_OBJECT 'N'

#define LEFT_OBJECT 'L'
#define RIGHT_OBJECT 'R'
#define CENTER_OBJECT 'C'
*/

char determine_turning_type(float rd_ultrasonic, float ld_ultrasonic){

  float us_right_distance_diff = rd_ultrasonic - ld_ultrasonic;
  float us_left_distance_diff = ld_ultrasonic - rd_ultrasonic;

  if (us_right_distance_diff >= MAX_DIFF_BETWEEN_SIDES){
    return RIGHT_TURN;
  } else if (us_left_distance_diff >= MAX_DIFF_BETWEEN_SIDES){
    return LEFT_TURN;
  }

  return PENDING_TURN;
}

void turn(char side){

  if (side != PENDING_TURN){
    int turn_us;
    int turn_angle;
    int center_angle;

    if (side == RIGHT_TURN){
      turn_us = RIGHT_US;
      turn_angle = LAP_TURN_ANGLE_RIGHT;
      center_angle = CENTER_RIGHT_ANGLE;
    } else {
      turn_us = LEFT_US;
      turn_angle = LAP_TURN_ANGLE_LEFT;
      center_angle = CENTER_LEFT_ANGLE;
    }

    if (get_ultrasonic_output(trig_pins[turn_us], echo_pins[turn_us]) > MAX_NO_WALL_DISTANCE && lap_stat == forward_lap)
    {
      us_no_wall_count++;
      if (us_no_wall_count >= MAX_NO_WALL_COUNT)
      {
        lap_distance = get_distance();
        lap_stat = doing_lap;
        move_for_angle(&old_angle, turn_angle, OBJECT_DETECTION_SPEED);
        lap_time = millis();
        us_no_wall_count = 0;
      }
    }

    else if (lap_stat == doing_lap && millis() - lap_time > 500)
    {
    if 
    (abs(turn_angle_deg - 0)   < FORWARD_ANGLE_DIFFERENCE ||
      abs(turn_angle_deg - 90)  < FORWARD_ANGLE_DIFFERENCE ||
      abs(turn_angle_deg - 180) < FORWARD_ANGLE_DIFFERENCE ||
      abs(turn_angle_deg - 270) < FORWARD_ANGLE_DIFFERENCE ||
      abs(turn_angle_deg + 90)  < FORWARD_ANGLE_DIFFERENCE ||
      abs(turn_angle_deg + 180) < FORWARD_ANGLE_DIFFERENCE ||
      abs(turn_angle_deg + 270) < FORWARD_ANGLE_DIFFERENCE ||
      get_distance() - lap_distance > MAX_LAP_DISTANCE ||
      millis() - lap_time > MAX_TURN_LAP_TIME)
      {
        lap_stat = forward_lap;
        move_for_angle(&old_angle, center_angle, OBJECT_DETECTION_SPEED);
      }
    }
  }
}

void avoid_forward_object_us(int turn_angle_deg)
{
  if ((get_ultrasonic_output(trig_pins[FRONT_US], echo_pins[FRONT_US]) < FRONT_OBJECT_DETECTION) && detect_object_state == NO_OBJECT)
  {
    disable_correctness = true;
    detect_object_state = OBJECT_DETECTED;
    set_speed(0);
    delay(50);
    move_for_angle(&old_angle, LEFT_OBJECT_ANGLE, OBJECT_DETECTION_SPEED);

    detect_object_time = millis();
    object_detection_distance = get_distance();
    detect_object_direction = LEFT_OBJECT_DETECTED;
  }

  else if (detect_object_state == OBJECT_DETECTED && (millis() - detect_object_time > 50))
  {
    us_turn_distance_before = get_distance() - object_detection_distance;
    if ((detect_object_direction == RIGHT_OBJECT_DETECTED) && ((get_ultrasonic_output(trig_pins[LEFT_US], echo_pins[LEFT_US]) < LEFT_OBJECT_DETECTION) || (get_distance() - object_detection_distance > MAX_TURN_DISTANCE)))
    {
      move_for_angle(&old_angle, 0, FORWARD_SPEED);
      detect_object_state = OBJECT_AVOIDED;
    }

    else if ((detect_object_direction == LEFT_OBJECT_DETECTED) && ((get_ultrasonic_output(trig_pins[RIGHT_US], echo_pins[RIGHT_US]) < RIGHT_OBJECT_DETECTION) || (get_distance() - object_detection_distance > MAX_TURN_DISTANCE)))
    {
      move_for_angle(&old_angle, 110, FORWARD_SPEED);
      detect_object_state = OBJECT_AVOIDED;
    }
    us_turn_distance_after = get_distance();
  }

  else if ((detect_object_state == OBJECT_AVOIDED) && (millis() - detect_object_time > 500) && ((turn_angle_deg < abs(5)) || get_distance() - us_turn_distance_after > us_turn_distance_before * 10))
  {
    detect_object_state = NO_OBJECT;
    if (old_angle > CENTER_RIGHT_ANGLE) 
    {
      move_for_angle(&old_angle, CENTER_RIGHT_ANGLE, FORWARD_SPEED);
    }

    else if (old_angle < CENTER_RIGHT_ANGLE)
    {
      move_for_angle(&old_angle, CENTER_LEFT_ANGLE, FORWARD_SPEED);
    }
    // disable_correctness = false;
  }
}

void correct_position(float turn_angle_deg)
{
  if (disable_correctness)
  {
    return;
  }


  if (Correctness_check_count < MAX_CORRECTNESS_COUNT && millis() - correctness_time > CORRECTNESS_CHECK_TIME && !correctness_flag)
  {
    
    current_distance = get_distance();
    correctness_flag = correct_forward(turn_angle_deg, &old_angle);

    if (correctness_flag) // if there's shift
    {
      Correctness_check_count++;
      correctness_distance = get_distance() - current_distance;  
    }

    else
    {
      correctness_distance = 0.0;
    }

    correctness_time += CORRECTNESS_CHECK_TIME;
  }
  
  if (correctness_flag && (millis() - correctness_time > 50) && ((get_distance() - correctness_distance - current_distance >= correctness_distance * 5) )) // || (turn_angle_deg < abs(MAX_DEGREE / 5)
  {
    correctness_flag = false;
    correctness_distance = 0.0;
    if (old_angle > CENTER_RIGHT_ANGLE)
    {
      move_for_angle(&old_angle, RE_CORRECT_LEFT_ANGLE, FORWARD_SPEED);
      delay(50);
      move_for_angle(&old_angle, CENTER_LEFT_ANGLE, FORWARD_SPEED);
    }

    else if (old_angle < CENTER_RIGHT_ANGLE)
    {
      move_for_angle(&old_angle, RE_CORRECT_RIGHT_ANGLE, FORWARD_SPEED);
      delay(50);
      move_for_angle(&old_angle, CENTER_RIGHT_ANGLE, FORWARD_SPEED);
    }
  }
}

//                   object color  number of pixels     Left/Right/Center  how far from center    imu dimantions--------------------------------------------------------  ultrasonics data --------------------------------------------  total moved distance 
// void get_inputs(char object_color, int object_area, char object_direction, int object_difference, float turn_angle, float rd_ultrasonic, float ld_ultrasonic, float fd_ultrasonic, float total_distance)
// {

//   // ====================================================================================================
//   // if there's an obstacle front you
//   if (object_color != NONE_OBJECT)
//   {
//     // if the object GREEN
//     if (object_color == GREEN_OBJECT)
//     {
//       if (object_direction == RIGHT_OBJECT)
//       {
//         // MOVE FORWARD
//         move_forward();
//         return_center();
//         // Function for checking if there's hazarad
//       }

//       else if (object_direction == LEFT_OBJECT || object_direction == CENTER_OBJECT)
//       {
//         // Will see the ultra sonic output (if i can turn)
//         // if can't turn, MOVE BackWard **************************************************** (if no time to turn)
//         if (fd_ultrasonic <= MAX_DISTANCE_FROM_OBJECT)
//         {
//           move_back();
//           delay(1 * 1000); // one second
//         }

//         // if can turn 
//         // will turn according to the 1- C/R, 2- difference 
//         else
//         {
//           move_forward();
//           turn_left();
//           if (turn_angle != -90) // if IMU feed back is not good
//           {
//             set_servo_angle(150);
//           }
//         }

//         // after turning, keep traking the IMU
//         // Function for checking if there's hazarad
//       }
//     }

//     // if the object RED
//     else
//     {
//       if (object_direction == RIGHT_OBJECT)
//       {
//         // MOVE FORWARD
//         // Function for checking if there's hazarad
//         move_forward();
//         return_center();
//       }

//       else if (object_direction == LEFT_OBJECT || object_direction == CENTER_OBJECT)
//       {
//         if (fd_ultrasonic <= MAX_DISTANCE_FROM_OBJECT)
//         {
//           move_back();
//         }

//         else
//         {
//           move_forward();
//           turn_left();
//           if (turn_angle != 90)
//           {
//             set_servo_angle(35);
//           }
//         }

//         // Will see the ultra sonic output (if i can turn)
//         // if can't turn, MOVE BackWard
//         // if can turn 
//         // will turn according to the 1- C/L, 2- difference 
//         // after turning, keep traking the IMU
//         // Function for checking if there's hazarad
//       }
//     }
    
//   }
//   // ====================================================================================================
  
//   // If there's no obstacels
//   else
//   {
//     move_forward();
//     // MOVE FORWARD
//     // Function for checking if there's hazarad

//     // if it's time to turn
//     if (fd_ultrasonic <= MAX_DISTANCE_FROM_WALL_FORWARD)
//     {
//       // Then it's ok to turn left
//       if (ld_ultrasonic > MAX_DISTANCE_FROM_WALL_LEFT)
//       {
        
//         if (turn_angle != 90)
//         {
//           set_servo_angle(35);
//         }

//         else
//         {
//           turn_left();
//         }
//         // turn the servo 90 degree (left)
//         // IMU Detect
//       }

//       // Then it's ok to turn right
//       else if (rd_ultrasonic > MAX_DISTANCE_FROM_WALL_RIGHT)
//       {

//         if (turn_angle != 90)
//         {
//           set_servo_angle(150);
//         }

//         else
//         {
//           turn_right();
//         }
//         // turn the servo -90 degree (RIGHT)
//         // IMU Detect
//       }
//     }
//   }

// }

/*
Inputs:
Camera: color, area, direction, difference
IMU: ax, ay, az, gx, gy, gz
Ultrasonic: rd, ld, fd
Motor_encoder: distance moved
*/ 

void print_inputs(char object_color, int object_area, char object_direction, int object_difference, float turn_angle, float rd_ultrasonic, float ld_ultrasonic, float fd_ultrasonic, float total_distance)
{
  Serial.print("Turn_Aangle: ");
  Serial.print(turn_angle);

  Serial.print("Ultrasonic: R: ");
  Serial.print(rd_ultrasonic);
  Serial.print(" F: ");
  Serial.print(fd_ultrasonic);
  Serial.print(" L: ");
  Serial.println(ld_ultrasonic);

  Serial.print("Toal Distance");
  Serial.println(total_distance);
  Serial.println();
  Serial.println("=====================================");
  Serial.println();
}
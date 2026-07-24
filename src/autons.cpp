#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

const double PI = 3.14159;
const double TAU = 2.0 * PI;
const double MM_TO_IN = 0.0393701;

const double PI_HALVES = PI / 2.0;
const double THREE_PI_HALVES = 3.0 * PI_HALVES;
const double PI_EIGHTHS = PI / 8.0;
const double THREE_PI_EIGHTHS = 3.0 * PI_EIGHTHS;

// These are out of 127
const int DRIVE_SPEED = 70;
const int TURN_SPEED = 50;
const int SWING_SPEED = 30;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(20.0, 0.0, 100.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

struct SensorData {
  Point position;
  double t;
  bool is_vertical;
  uint8_t sensor_port;
};

vector<SensorData> sensors = {
    {{-5.5, 8.0}, THREE_PI_HALVES, false, LEFT_SENSOR_PORT},
    {{3.5, 8.0}, PI, true, FRONT_SENSOR_PORT},
    {{5.5, 8.0}, PI_HALVES, false, RIGHT_SENSOR_PORT},
    {{5.0, -3.0}, 0.0, true, BACK_SENSOR_PORT},
};

double distance_sensor_get_axis(double wall_theta, bool wall_is_vertical, SensorData sensor_data) {
  double robot_theta = chassis.odom_theta_get() * PI / 180.0;

  double sensor_lx = sensor_data.position.x;
  double sensor_ly = sensor_data.position.y;
  double sensor_lt = sensor_data.t;
  bool sensor_is_vertical = sensor_data.is_vertical;
  pros::Distance sensor(sensor_data.sensor_port);

  double sensor_wall_theta = sensor_lt - wall_theta - robot_theta;
  double sensor_wall_axis = cos(sensor_wall_theta) * sensor.get_distance() * MM_TO_IN;
  double sensor_center_theta;

  if (sensor_is_vertical == wall_is_vertical) {
    sensor_center_theta = atan(sensor_ly / sensor_lx) + sensor_wall_theta;
  } else {
    sensor_center_theta = atan(-sensor_lx / sensor_ly) + sensor_wall_theta;
  }

  double sensor_center_dist = sqrt(sensor_ly * sensor_ly + sensor_lx * sensor_lx);
  double sensor_center_axis = cos(sensor_center_theta) * sensor_center_dist;
  double center_wall_axis = sensor_wall_axis + sensor_center_axis;

  if (wall_is_vertical) {
    ez::screen_print("y sensor: " + util::to_string_with_precision(sensor_data.sensor_port), 2);
  } else {
    ez::screen_print("x sensor: " + util::to_string_with_precision(sensor_data.sensor_port), 1);
  }

  return center_wall_axis;
}

void distance_sensor_reset() {
  // Is each coordinate negative? Determines quadrant
  bool negative_y = chassis.odom_y_get() < 0;
  bool negative_x = chassis.odom_x_get() < 0;

  // What are the angles of the walls to get the y pos and the x pos?
  // If negative_y, returns 0. Otherwise, returns π
  double y_wall_angle = negative_y ? 0 : PI;
  // If negative_x, returns 3π/2. Otherwise, returns π/2
  double x_wall_angle = negative_x ? THREE_PI_HALVES : PI_HALVES;

  // What are the coords of the walls to get the y pos and the x pos?
  // If negative_y, returns -70.5. Otherwise, returns 70.5
  double y_wall_y = negative_y ? -70.5 : 70.5;
  // If negative_x, returns -70.5. Otherwise, returns 70.5
  double x_wall_x = negative_x ? -70.5 : 70.5;

  // Sensor detecting each coordinate's value
  // Defaults to nonexistent sensor to indicate it hasn't been found
  SensorData x_sensor_data = {0, 0, 0, false, 255};
  SensorData y_sensor_data = {0, 0, 0, false, 255};

  // Angle of robot in radians
  double robot_theta = chassis.odom_theta_get() * PI / 180.0;

  // Check each sensor to see if it works
  for (int i = 0; i < sensors.size(); i++) {
    // Get the ith sensor's data
    SensorData sensor_data = sensors[i];
    // Get the actual sensor
    pros::Distance sensor(sensor_data.sensor_port);

    // NaN is the only float not equal to itself
    // NaN indicates no distance reading
    if (sensor.get_distance() != sensor.get_distance()) {
      ez::screen_print("Port " + util::to_string_with_precision(sensor.get_port(), 0) +
                          "has no distance reading", sensor.get_port());
      continue;
    }
    else {
      // ez::screen_print("Port " + util::to_string_with_precision(sensor.get_port()) +
      //                      "has distance reading", sensor.get_port());
    }

    // Angle at which the sensor is looking
    double detection_angle = sensor_data.t - robot_theta + PI_HALVES;

    // X coordinate at which the sensor would see the wall we are getting the y coord off of if it could
    double y_sight_x = sensor_data.position.x - (sensor_data.position.y - y_wall_y) / tan(detection_angle);

    // If the x coordinate of the wall sight point is not in [-70.5, 70.5], a different wall is in the way
    if (y_sight_x < 70.5 && y_sight_x > -70.5) {
      double sensor_wall_t = sensor_data.t - y_wall_angle - robot_theta;

      while(sensor_wall_t < 0.0) {
        sensor_wall_t += TAU;
      }
      while(sensor_wall_t > TAU) {
        sensor_wall_t -= TAU;
      }
      
      // Ratio between the distance sensor reading and the vertical distance from the sensor to the wall
      double reading_dist_ratio = cos(sensor_wall_t);

      // Checks if the dist ratio would put the robot behind the wall
      // If so, the sensor is actually facing backwards, and can't get a real reading
      if (reading_dist_ratio >= 0.0) {
        // The sensor is really facing the wall, so we'll use it to get the robot's y coord
        y_sensor_data = sensor_data;
        ez::screen_print("Port " + util::to_string_with_precision(sensor.get_port(), 0) +
                           " was chosen v (" + util::to_string_with_precision(sensor_wall_t)
                           + ")", sensor.get_port());
      }
      else {
        ez::screen_print("Port " + util::to_string_with_precision(sensor.get_port(), 0) +
                           " was not chosen v (" + util::to_string_with_precision(sensor_wall_t)
                           + ")", sensor.get_port());
      }

      // No point in checking if this sensor could see the wall used to get the x coordinate
      // because we know it can't
      continue;
    }

    // Y coordinate at which the sensor would see the wall we are getting the x coord off of if it could
    double x_sight_y = tan(detection_angle) * (x_wall_x - sensor_data.position.x) + sensor_data.position.y;

    // If the y coordinate of the wall sight point is not in [-70.5, 70.5], a different wall is in the way
    if (x_sight_y < 70.5 && x_sight_y > -70.5) {
      double sensor_wall_t = sensor_data.t - x_wall_angle - robot_theta;

      while(sensor_wall_t < 0.0) {
        sensor_wall_t += TAU;
      }
      while(sensor_wall_t > TAU) {
        sensor_wall_t -= TAU;
      }

      // Ratio between the distance sensor reading and the horizontal distance from the sensor to the wall
      double reading_dist_ratio = cos(sensor_wall_t);

      // Checks if the dist ratio would put the robot behind the wall
      // If so, the sensor is actually facing backwards, and can't get a real reading
      if (reading_dist_ratio >= 0.0) {
        // The sensor is really facing the wall, so we'll use it to get the robot's x coord
        x_sensor_data = sensor_data;
        ez::screen_print("Port " + util::to_string_with_precision(sensor.get_port(), 0) +
                           " was chosen h (" + util::to_string_with_precision(sensor_wall_t)
                           + ")", sensor.get_port());
      }
      else {
        ez::screen_print("Port " + util::to_string_with_precision(sensor.get_port(), 0) +
                           " was not chosen h (" + util::to_string_with_precision(sensor_wall_t)
                           + ")", sensor.get_port());
      }

      continue;
    }

    ez::screen_print("Port " + util::to_string_with_precision(sensor.get_port()) +
                      " sees no wall", sensor.get_port());
  }

  // If either sensor hasn't been found, give up
  if (x_sensor_data.sensor_port == 255 || y_sensor_data.sensor_port == 255) {
    ez::screen_print("Sensors not found", 5);

    // If x sensor's port is 255, it wasn't found
    if (x_sensor_data.sensor_port == 255) {
      ez::screen_print("x sensor not found", 6);
    }
    else {
      ez::screen_print("x sensor found", 6);
    }

    // If y sensor's port is 255, it wasn't found
    if (y_sensor_data.sensor_port == 255) {
      ez::screen_print("y sensor not found", 7);
    }
    else {
      ez::screen_print("y sensor found", 7);
    }

    return;
  }

  chassis.odom_x_set(70.5 - distance_sensor_get_axis(x_wall_angle, false, x_sensor_data));
  if (negative_x) {
    chassis.odom_x_set(-chassis.odom_x_get());
  }
  chassis.odom_y_set(70.5 - distance_sensor_get_axis(y_wall_angle, true, y_sensor_data));
  if (negative_y) {
    chassis.odom_y_set(-chassis.odom_y_get());
  }

  pros::Distance x_sensor(x_sensor_data.sensor_port);
  pros::Distance y_sensor(y_sensor_data.sensor_port);

  double robot_angle = chassis.odom_theta_get();

  while (robot_angle < 0.0) {
    robot_angle += 360.0;
  }

  while (robot_angle > 360.0) {
    robot_angle -= 360.0;
  }

  ez::screen_print("x_sensor: " + util::to_string_with_precision(x_sensor.get_distance() * MM_TO_IN) +
                    "\ny_sensor: " + util::to_string_with_precision(y_sensor.get_distance() * MM_TO_IN) +
                    "\nx: " + util::to_string_with_precision(chassis.odom_x_get()) +
                    "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                    "\na: " + util::to_string_with_precision(robot_angle),
                    3);
}

/*
  Tall robot's skillful, elegant, and superb auton.

This auton accomplishes amazing works such as putting
balls in goals, spinning, and moving with precision.
It can do all of these tasks with exceptional consistency.

O’ Tall Robot, may your movements be most precise, your path-following certain and consistent
O’ Tall Robot, may youse be freed from the capricious, everchanging rule of randomness

Tall Robot X was great! We love it! All else is slander

Section of supposed Tall Robot X slander:
-
  Tall Robot X was an ill-mannered, unruly menace who sought, with malicious intent the disruption of his superiors
His rebellious, devious nature-caused by Luke taking Tall Robot X out of his natural environment, and inciting 
confusion and discomfort. this Luke-caused nature induced his ill-concieved defiant efforts were short-lived and 
  pitiful. Even in complaince, he was a robot of poor work-ethic, and contributed, at a maximum, only lousy efforts.
It is likely that his inability to route, his non-functioning spacial reasoning, and inherent stupidity drove
him to the fit of rebelious insanity.
  His children inherited his lackadaisical and impetuous propensities, such that they continued his vicious mission
of foolish refusal of contribution, and insufferable obstinacy to comply.
  It is for these reasons that we regard Tall Robot X as a vile stain tarnishing the pure generations of Tall Robots.
- (It's all false)

This auton's prices are as follows:
$14.99 with free shipping or $9.99 without free shipping.

              Tall Robot Graveyard
                 Death count: 13

Rest in peace Tall Robot I (cause of death: blood loss)
Rest in peace Tall Robot II (cause of death: heart attack)
Rest in peace Tall Robot III (cause of death: brain aneurysm)
Rest in peace Tall Robot IV (cause of death: overexertion)
Rest in peace Tall Robot V (cause of death: overexhaustion)
Rest in peace Tall Robot VI (cause of death: took his own life)
Rest in peace Tall Robot VII (cause of death: excessive cranial injuries)
Rest in peace Tall Robot VIII (cause of death: decapitation)
Rest in peace Tall Robot IX (cause of death: old age)
Rest in peace Tall Robot X (cause of death: dismembered by Ian)
Rest in peace Tall Robot XI (cause of death: had a heart attack after seeing Troy)
Rest in peace Tall Robot XII (cause of death: coronary heart disease)
Rest in peace Tall Robot XIII (cause of death: impaled by a spike in a parking zone)
Rest in peace Tall Robot XIV (cause of death: insomnia)
Rest in peace Tall Robot XV (cause of death: organ rejection)



                 
                              The Big-Robot-New-Code Law
Preamble
  We the people of Big-Robot-New-Code made this law in order to prohibit offenders from 
  abusing their power over the file in order to detrement their peers' lives. We would like to state that 
  without these laws, no man, woman, or child could feel safe in their own .cpp file from ascii art
  and malicious ctrl+z-ing.
    
Section A. 
Minor offenses of the law

  Article I - Attempted External Tampering.
  Should an individaul attempt to forcibly tamper with the device of another, without the
  endorsement of the tampered, through means including, but not confined to the following:
  
    - Entering undesired inputs on anothers device
  
  They shall be punished by being kicked from the session once 
  irrespective of the persecutor's intented form of external tampering

  Article II - Forced following.
  Should an individual force another unwilling individual to follow them,
  they shall be kicked once per person per time they force that person to follow them

Section B.
Moderate criminal offenses of the law

  Article I - External Tampering.
  Should an individaul forcibly tamper with the device of another, without the
  endorsment of the tampered, through means including, but not confined to the following:
    
    - Entering undesired inputs on anothers device
  
  They shall be punished depending on the severity of the reprecussions of the function entered,
  in accordance to the statements below:
  
    - Solely asthetic hinderances will result in the persecutor being punished by being kicked from the session twice
  
    - Tampering that leads to the user being temporarily unable to access the code will be punished by being kicked
    until they can rejoin
      - Exception: If the president commits such an offense, they may rejoin to let the person back in
  
    - Tampering that leads to further damage will lead to being kicked for two hours

Section C.
Severe criminal offenses of the law

  Article I - Unpermitted importation of Ascii art 
  Should an individual import Ascii art, without unanimous agreement of all members of the liveshare session;
  That has the dimensions equal to or exceeding 5 characters tall and/or wide
  and isn't a 1 character tall string imbedded within a longer string of text designed to embody an emotion
  or an expression

  Examples of permissible text art:
  (╯°□°)╯︵ ┻━┻
  ☆*: .｡. o(≧▽≦)o .｡.:*☆
  ಥ_ಥ
  ᓚᘏᗢ
  (((φ(◎ロ◎;)φ)))
  []~(￣▽￣)~*
  ヾ(•ω•`)o
  ο(=•ω＜=)ρ⌒☆
  ━((*′д｀)爻(′д｀*))━!!!!
  :D
  ( ͡°( ͡° ͜ʖ( ͡° ͜ʖ ͡°)ʖ ͡°) ͡°)
  (￣ε(#￣)☆╰╮o(￣皿￣///)
  ε=ε=ε=┏(゜ロ゜;)┛
  
  They shall be punished by being removed from the liveshare session five times,
  irrespective of the severity and size of the Ascii art imported

  Article II - Malicious Undo Harm
  Undoing other's writing intentionally is punishable with two kicks per undo.
  
  Article III - Slander
  Lying about someone (including a Tall Robot) shall be punishable with five kicks.

Section D.
Extremely heinous offenses

  Article I - Deleting the code.
  Should an individual delete at least one line of code with malicious intent,
  they shall be banished for the rest of the day.

  Article II - Battery.
  Should an individual commit battery against another person, including through the robot,
  they shall be be banished for the rest of the day.
  
  Article III - Homicide.
  Should an individual commit homicide against another person,
  they shall be permanently removed from the group.

  Article IV - Nuclear Bombing
  Should an individual utilize nuclear bombs with any intent whatsoever,
  they shall be permanently removed from the group.
  
  Article V - Editing the Law Without Majority Consent
  Should an individual edit the law without at least two thirds of members agreeing,
  they shall be kicked for the rest of the day

Section π.
Voting Procedures and Governmental Power

  Article I - Powers of the President
  The president shall have the folder downloaded to their computer and shall host the live share session.
  The president is able to kick members from the session in accordance with the law.
  The president is responsible for making commits when a feature is added
  
  Article II - Voting Procedures
  During an election, each member must vote for another member to be the president in a manner such that
  no other member knows what they have voted until the votes are counted.
  The member who gets the most votes is elected the president
  In the event of a tie, the member that was voted for by the current president becomes the new president

  Article III - Transferral of Power
  When the president changes, the current president must commit the current state of the repo and push to
  main. Afterwards, the new president shall pull from main and start a new liveshare session.

  Article IV - Vote of No Confidence
  If all non-president members unanimously vote that the current president is not following the law,
  the president is impeached. They must choose a different member to become the new president. Transferral
  of Power occurs as usual. If the president fails to comply, they are removed from the group.

  Article V - Daily Elections
  At the start of each day, a vote is held to elect the new president.

*/
void auton_tall_robot() {
  chassis.odom_xyt_set(50_in, -13_in, 180_deg);

  pros::delay(10);

  distance_sensor_reset();

  pros::delay(10);

  // go down to bottom ball loader's y coords
  chassis.pid_turn_set({50_in, -48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{50_in, -48_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();

  distance_sensor_reset();

  match_loader.set_value(true);

  // ram into ball loader and load balls
  chassis.pid_turn_set({68_in, -48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.drive_set(31, 31);
  pros::delay(800);

  chassis.pid_turn_set({20_in, -48_in}, rev, TURN_SPEED);
  chassis.pid_wait();

  intake.move(127);
  pros::delay(500);

  // drive to bottom ball placement place and place balls into it
  top_thing.set_value(true);

  chassis.drive_set(-63, -63);
  pros::delay(800);

  ball_shooter.move_relative(110.0, 80);
  pros::delay(800);
  ball_shooter.move_relative(-110.0, 80);

  match_loader.set_value(false);

  chassis.odom_xy_set(27.5_in, -48_in);

  distance_sensor_reset();

  // drive out of the placement placea
  chassis.pid_turn_set({36_in, -48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{36_in, -48_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();

  chassis.pid_turn_set({36_in, -36_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{36_in, -36_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();

  // grab balls
  chassis.pid_turn_set({18_in, -18_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{18_in, -18_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();

  // move away from balls
  chassis.pid_turn_set({24_in, -24_in}, rev, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{24_in, -24_in}, rev, DRIVE_SPEED});
  chassis.pid_wait();

  distance_sensor_reset();

  top_thing.set_value(false);

  // turn around and shoot balls into middle goal
  chassis.pid_turn_relative_set(180_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{12_in, -12_in}, rev, DRIVE_SPEED});
  chassis.pid_wait();

  ball_shooter.move_relative(110.0, 40);
  pros::delay(800);
  ball_shooter.move_relative(-110.0, 40);

  distance_sensor_reset();

  // drive out of middle goal area
  chassis.pid_turn_set({21_in, -21_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{21_in, -21_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();

  // intake upper middle field balls
  chassis.pid_turn_set({21_in, 30_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{21_in, 30_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();

  distance_sensor_reset();

  chassis.pid_turn_set({39_in, 48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{39_in, 48_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();

  match_loader.set_value(true);

  // ram into ball loader and load balls
  chassis.pid_turn_set({68_in, 48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.drive_set(31, 31);
  pros::delay(800);

  distance_sensor_reset();

  chassis.pid_turn_set({20_in, 48_in}, rev, TURN_SPEED);

  intake.move(127);
  pros::delay(500);

  // drive to top ball placement place and place balls into it
  top_thing.set_value(true);

  chassis.drive_set(-63, -63);
  pros::delay(800);

  ball_shooter.move_relative(110.0, 80);
  pros::delay(800);
  ball_shooter.move_relative(-110.0, 80);

  match_loader.set_value(false);

  chassis.odom_xy_set(27.5_in, 48_in);

  distance_sensor_reset();
}

void distance_sensor_reset_test() {
  chassis.odom_xyt_set(48_in, -48_in, 0_deg);
  distance_sensor_reset();
}

void pick_up_ball() {
  ez::screen_print("Auton running");
  chassis.odom_xyt_set(0_in, -48_in, 0_deg);
  intake.move(127);
  chassis.pid_turn_set({48_in, 0_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{48_in, 0_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();
  match_loader.set_value(true);
  pros::delay(100);
  match_loader.set_value(false);
  chassis.pid_turn_set({0_in, 48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, 48_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set({-12_in, 12_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{-12_in, 12_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set({-30_in, 30_in}, rev, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{-30_in, 30_in}, rev, DRIVE_SPEED});
  chassis.pid_wait();
  match_loader.set_value(true);
  top_thing.set_value(true);
  ball_shooter.move_relative(110.0, 80);
  pros::delay(800);
  ball_shooter.move_relative(-110.0, 80);
  match_loader.set_value(false);
  top_thing.set_value(false);
  chassis.pid_turn_set({-12_in, 12_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{-12_in, 12_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set({0_in, 48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, 48_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set(0, TURN_SPEED);
  chassis.pid_wait();
}

void drive_to_other_end_points() {
  ez::screen_print("Auton running");
  chassis.odom_xyt_set(0_in, -48_in, 0_deg);
  chassis.pid_turn_set({36_in, 0_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{36_in, 0_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set({0_in, 48_in}, fwd, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, 48_in}, fwd, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set(0, TURN_SPEED);
  chassis.pid_wait();
}

void drive_to_other_end_reversed_points() {
  ez::screen_print("Auton running");
  chassis.odom_xyt_set(0_in, 48_in, 0_deg);
  chassis.pid_turn_set({36_in, 0_in}, rev, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{36_in, 0_in}, rev, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set({0_in, -48_in}, rev, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -48_in}, rev, DRIVE_SPEED});
  chassis.pid_wait();
  chassis.pid_turn_set(0, TURN_SPEED);
  chassis.pid_wait();
}

void drive_to_other_end() {
  ez::screen_print("Auton running");
  chassis.pid_turn_set(37_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(60_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_turn_set(-37_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(60_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

void drive_to_other_end_reversed() {
  ez::screen_print("Auton running");
  chassis.pid_turn_set(-37_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-60_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_turn_set(37_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-60_in, DRIVE_SPEED);
  chassis.pid_wait();
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();

  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}

// . . .
// Make your own autonomous functions here!
// . . .
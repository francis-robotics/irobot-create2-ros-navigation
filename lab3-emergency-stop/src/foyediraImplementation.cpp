/* Completed Lab 3 for foyedira. Original TODO comments identify the handout tasks.
   Uses the working Lab 1 pose/limiter/rotation logic, with bumper checks added. */
/*******************************************************************************************************************
*
*   Lab Exercise 3: Emergency stop for the iRobot Create 2 mobile robot
*
*   Implementation of the divide-and-conquer go-to-pose algorithm (goto1)
*   and the MIMO go-to-pose algorithm (goto2) on the iRobot Create 2 mobile robot
*
*   This is the implementation file.
*   For documentation, please see the application file
*
*   David Vernon
*   1 November 2021
*
*   Audit Trail
*   -----------
*   19 October 2026  Dev Rawal: updated for Fall 2026; marked the student tasks; setpose works for any pose;
*                    goto2 velocity limits fixed; explicit stops, goal timeout and 3 m safety limit added.
*   19 October 2026  Dev Rawal: Lab Exercise 3 (students copy in their Lab 1 code); TODO 2 to TODO 4 bumper.
*
*******************************************************************************************************************/

#include <lab3/foyedira.h>


/******************************************************************************

global variables with the current robot pose

*******************************************************************************/

float                  current_x         = 0;     // robot pose in the world frame of reference      (set in Lab 1 TODO 1)
float                  current_y         = 0;
float                  current_theta     = 0;
float                  odom_x            = 0;     // robot pose in the odometry frame of reference   (set in Lab 1 TODO 1)
float                  odom_y            = 0;
float                  odom_theta        = 0;
float                  adjustment_x      = 0;     // change of frame of reference                    (set by setOdometryPose)
float                  adjustment_y      = 0;
float                  adjustment_theta  = 0;
float                  setpose_x         = 0;     // position registered by the last setpose command  (MAX_DISTANCE check)
float                  setpose_y         = 0;
ros::WallTime          last_odometry_time;
bool                   bumper_pressed = false; // latched contact
bool                   odometry_received = false; // true once the callback has computed a valid pose (set in Lab 1 TODO 1)



/******************************************************************************

odomMessageReceived

Callback function, executed each time a new pose message arrives

*******************************************************************************/

void odomMessageReceived(const nav_msgs::Odometry& msg) {

   bool debug = true;   // true: print the pose (useful when testing TODO 1)

   /* ============================================================================================================ */
   /* TODO 1 (handout Section 3): robot pose from the odometry message                                             */
   /*                                                                                                              */
   /* (a) odom_x     = msg.pose.pose.position.x                                                                    */
   /*     odom_y     = msg.pose.pose.position.y                                                                    */
   /*     odom_theta = 2 * atan2(z, w)    with  z = msg.pose.pose.orientation.z,  w = msg.pose.pose.orientation.w  */
   /*                                                                                                              */
   /* (b) odometry frame  =>  world frame (the frame chosen with setpose):                                         */
   /*     current_x = odom_x * cos(adjustment_theta) - odom_y * sin(adjustment_theta) + adjustment_x               */
   /*     current_y = odom_x * sin(adjustment_theta) + odom_y * cos(adjustment_theta) + adjustment_y               */
   /*                                                                                                              */
   /* (c) current_theta = odom_theta + adjustment_theta, then wrap it into [-PI, PI]                               */
   /*                                                                                                              */
   /* (d) odometry_received = true     (the robot does not move until this is set)                                 */
   /* ============================================================================================================ */

   /* --- TODO 1: write your code here --- */
   odom_x = msg.pose.pose.position.x;
   odom_y = msg.pose.pose.position.y;
   odom_theta = 2.0 * atan2(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w);

   const float c = cos(adjustment_theta);
   const float s = sin(adjustment_theta);
   current_x = c * odom_x - s * odom_y + adjustment_x;
   current_y = s * odom_x + c * odom_y + adjustment_y;
   current_theta = odom_theta + adjustment_theta;
   while (current_theta > PI) current_theta -= 2 * PI;
   while (current_theta < -PI) current_theta += 2 * PI;
   
   odometry_received = true;
   last_odometry_time = ros::WallTime::now();



   if (debug) {
      printf("Odometry: position = (%5.3f, %5.3f) orientation = %5.3f\n", current_x, current_y, current_theta);
   }
}



/******************************************************************************

limitVelocity

Keep the sign of velocity and clamp its size:  min_velocity <= |result| <= max_velocity
(velocity = 0  =>  result = 0)

*******************************************************************************/

float limitVelocity(float velocity, float min_velocity, float max_velocity) {

   // TODO 2: preserve zero; limit nonzero commands without changing their sign.
   if (velocity == 0.0f)
      return 0.0f;

   if (fabs(velocity) < min_velocity)
      return signnum(velocity) * min_velocity;

   if (fabs(velocity) > max_velocity)
      return signnum(velocity) * max_velocity;

   return velocity;
}



/******************************************************************************

rotateToGoalOrientation

Rotate the robot in place until its heading matches the goal orientation theta

Called by goToPoseDQ (with angle_gain_dq) and goToPoseMIMO1 (with angle_gain_mimo)
once the robot has reached the goal position

*******************************************************************************/

void rotateToGoalOrientation(
      float theta,
      float angle_gain,
      locomotionParameterDataType locomotionParameterData,
      ros::Publisher pub,
      ros::Rate rate) {

   geometry_msgs::Twist msg;
   const ros::WallTime start_time = ros::WallTime::now();

   while (ros::ok()) {

      ros::spinOnce();
      if (emergencyStop(pub, rate)) return;  // Lab 3 TODO 4: final turn
      if (!motionFeedbackOK(pub)) return;

      float angle_error = theta - current_theta;

      while (angle_error > PI)
         angle_error -= 2 * PI;

      while (angle_error < -PI)
         angle_error += 2 * PI;

      if (fabs(angle_error) <=
          locomotionParameterData.angle_tolerance_orienting) {
         return;
      }

      if ((ros::WallTime::now() - start_time).toSec()
          >= GOAL_TIMEOUT) {
         ROS_WARN("Goal orientation timed out");
         return;
      }

      msg.linear.x = 0.0;

      msg.angular.z = limitVelocity(
         angle_gain * angle_error,
         locomotionParameterData.min_angular_velocity,
         locomotionParameterData.max_angular_velocity);

      pub.publish(msg);
      rate.sleep();
   }
}



/*******************************************************************************

readLocomotionParameterData

Read locomotion parameters from file

*******************************************************************************/

void readLocomotionParameterData(char filename[], struct locomotionParameterDataType *locomotionParameterData) {

   bool debug = false;
   int j;
   int number_found = 0;         // number of parameters found in the file
   bool found;

   keyword keylist[NUMBER_OF_KEYS] = {
      "position_tolerance",
      "angle_tolerance_orienting",
      "angle_tolerance_going",
      "position_gain_dq",
      "angle_gain_dq",
      "position_gain_mimo",
      "angle_gain_mimo",
      "min_linear_velocity",
      "max_linear_velocity",
      "min_angular_velocity",
      "max_angular_velocity"
   };

   keyword key;                  // the key string when reading parameters

   char input_string[STRING_LENGTH];
   FILE *fp_config;

   if ((fp_config = fopen(filename,"r")) == 0) {
      printf("Error can't open locomotion parameter file %s\n",filename);
      prompt_and_exit(0);
   }

   /*** set default values ***/

   locomotionParameterData->position_tolerance        = 0.025;
   locomotionParameterData->angle_tolerance_orienting = 0.075;
   locomotionParameterData->angle_tolerance_going     = 0.075;
   locomotionParameterData->position_gain_dq          = 0.3;
   locomotionParameterData->angle_gain_dq             = 0.3;
   locomotionParameterData->position_gain_mimo        = 0.2;
   locomotionParameterData->angle_gain_mimo           = 0.5;
   locomotionParameterData->min_linear_velocity       = 0.015;
   locomotionParameterData->max_linear_velocity       = 0.2;
   locomotionParameterData->min_angular_velocity      = 0.09;
   locomotionParameterData->max_angular_velocity      = 1.0;


   /*** get the key-value pairs, one per line; blank lines and lines starting with # are ignored ***/

   while (fgets(input_string, STRING_LENGTH, fp_config) != NULL) {

      /* extract the key */

      key[0] = '\0';
      sscanf(input_string, " %39s", key);

      if (key[0] == '\0' || key[0] == '#') continue;   // blank line or comment

      for (j=0; j < (int) strlen(key); j++)
         key[j] = tolower(key[j]);

      found = false;

      for (j=0; j < NUMBER_OF_KEYS; j++) {
         if (strcmp(key,keylist[j]) == 0) {
            found = true;
            number_found++;
            switch (j) {
            case 0:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->position_tolerance));         // position_tolerance
                     break;
            case 1:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->angle_tolerance_orienting));  // angle_tolerance_orienting
                     break;
            case 2:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->angle_tolerance_going));      // angle_tolerance_going
                     break;
            case 3:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->position_gain_dq));           // position_gain_dq
                     break;
            case 4:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->angle_gain_dq));              // angle_gain_dq
                     break;
            case 5:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->position_gain_mimo));         // position_gain_mimo
                     break;
            case 6:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->angle_gain_mimo));            // angle_gain_mimo
                     break;
            case 7:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->min_linear_velocity));        // min_linear_velocity
                     break;
            case 8:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->max_linear_velocity));        // max_linear_velocity
                     break;
            case 9:  sscanf(input_string, " %39s %f", key, &(locomotionParameterData->min_angular_velocity));       // min_angular_velocity
                     break;
            case 10: sscanf(input_string, " %39s %f", key, &(locomotionParameterData->max_angular_velocity));       // max_angular_velocity
                     break;
            }
         }
      }

      if (!found) printf("Warning: unknown parameter %s in %s; ignored\n", key, filename);
   }

   fclose(fp_config);

   if (number_found < NUMBER_OF_KEYS) {
      printf("Warning: only %d of the %d parameters were found in %s; default values are used for the others\n",
             number_found, NUMBER_OF_KEYS, filename);
   }

   if (debug) {
      printf("POSITION_TOLERANCE:        %f\n",locomotionParameterData->position_tolerance);
      printf("ANGLE_TOLERANCE_ORIENTING: %f\n",locomotionParameterData->angle_tolerance_orienting);
      printf("ANGLE_TOLERANCE_GOING:     %f\n",locomotionParameterData->angle_tolerance_going);
      printf("POSITION_GAIN_DQ:          %f\n",locomotionParameterData->position_gain_dq);
      printf("ANGLE_GAIN_DQ:             %f\n",locomotionParameterData->angle_gain_dq);
      printf("POSITION_GAIN_MIMO:        %f\n",locomotionParameterData->position_gain_mimo);
      printf("ANGLE_GAIN_MIMO:           %f\n",locomotionParameterData->angle_gain_mimo);
      printf("MIN_LINEAR_VELOCITY:       %f\n",locomotionParameterData->min_linear_velocity);
      printf("MAX_LINEAR_VELOCITY:       %f\n",locomotionParameterData->max_linear_velocity);
      printf("MIN_ANGULAR_VELOCITY:      %f\n",locomotionParameterData->min_angular_velocity);
      printf("MAX_ANGULAR_VELOCITY:      %f\n",locomotionParameterData->max_angular_velocity);
   }
}



/*********************************************************************************

findMinimumVelocities

Find the minimum linear and angular velocities that alter the odometry data

Used only when calibrating the robot; the call in the application file is commented out

**********************************************************************************/

void findMinimumVelocities(ros::Publisher pub, ros::Rate rate, float max_linear_velocity,  float max_angular_velocity) {

   geometry_msgs::Twist msg;

   float                min_angular_velocity;
   float                min_linear_velocity;

   float                temp_x;
   float                temp_y;
   float                temp_theta;

   float                step = 0.01;  // the decrement we use when identifying the minimum linear and angular velocities.

   if (!waitForOdometry(ODOMETRY_TIMEOUT)) {
      printf("Error: no odometry received; calibration abandoned\n");
      return;
   }

   min_linear_velocity = max_linear_velocity; // this is the maximum allowable linear velocity

   do {
      temp_x = current_x;
      temp_y = current_y;

      min_linear_velocity = min_linear_velocity - step;

      msg.linear.x = min_linear_velocity;
      msg.angular.z = 0;

      if (!ros::ok()) { stopRobot(pub); return; }

      pub.publish(msg);              // Publish the message

      rate.sleep(); // Wait until it's time for another iteration

      sleep(1);
      ros::spinOnce();

      printf("temp_x,y %f, %f; current_x,y %f %f; min_linear_velocity %f\n", temp_x, temp_y, current_x, current_y, min_linear_velocity);

   } while (((temp_x != current_x) || (temp_y != current_y)) && ros::ok());

   min_linear_velocity += step; // use the last value that produced a change in either x or y

   printf("Minimum linear velocity = %f\n", min_linear_velocity);


   min_angular_velocity = max_angular_velocity; // this is the maximum allowable angular velocity

   do {
      temp_theta = current_theta;

      min_angular_velocity = min_angular_velocity - step;

      msg.linear.x = 0;
      msg.angular.z = min_angular_velocity;

      if (!ros::ok()) { stopRobot(pub); return; }

      pub.publish(msg); // Publish the message

      rate.sleep(); // Wait until it's time for another iteration

      sleep(1);
      ros::spinOnce();

      printf("temp_theta %f; current_theta %f; min_angular_velocity %f\n", temp_theta, current_theta,  min_angular_velocity);

   } while ((temp_theta != current_theta) && ros::ok());

   min_angular_velocity += step; // use the last value that produced a change in theta

   printf("Minimum angular velocity = %f\n", min_angular_velocity);

   stopRobot(pub);
}



/*********************************************************************************

waitForOdometry

Process callbacks until odomMessageReceived() has computed a valid pose
(i.e., until it sets odometry_received) or until timeout seconds have elapsed

Returns true if a valid pose is available

**********************************************************************************/

bool waitForOdometry(float timeout) {

   ros::Time start_time = ros::Time::now();

   ros::spinOnce();

   while (!odometry_received && ros::ok() && (ros::Time::now() - start_time).toSec() < timeout) {
      ros::Duration(0.05).sleep();
      ros::spinOnce();
   }

   if (!odometry_received) {
      printf("Error: no robot pose has been computed by odomMessageReceived() after %3.1f s\n", timeout);
      printf("       Check that the Create driver is running and publishing on the odom topic\n");
      printf("       and that your Lab 1 TODO 1 code sets odometry_received = true\n");
   }

   return odometry_received;
}



/*********************************************************************************

setOdometryPose

Initialize the pose returned by the callback that services the subscription to the odom topic

Odometry provides relative position orientation. Since we can't assume what odometry data is published
on the odom topic on start up, we use two extra sets of variables for the x, y, and theta values:
adjustment variables and current variables.

The adjustment variables change the odometry frame of reference to the world frame in which the robot has
the pose (x, y, theta) given in the setpose command:

- adjustment_theta = theta - odom theta
- (adjustment_x, adjustment_y) = (x, y) - odom position rotated about Z by adjustment_theta

The callback (Lab 1 TODO 1) rotates the odom position by adjustment_theta, adds (adjustment_x, adjustment_y), and
adds adjustment_theta to the odom heading: at the setpose command this gives exactly (x, y, theta).

**********************************************************************************/

void setOdometryPose(float x, float y, float theta) {

   bool debug = false;

   /* make sure the callback has computed a pose (Lab 1 TODO 1) before using odom_x, odom_y, and odom_theta */

   if (!waitForOdometry(ODOMETRY_TIMEOUT)) {
      prompt_and_exit(1);
   }

   sleep(1);        // allow the robot to settle and new messages to be published on the odom topic
   ros::spinOnce();

   adjustment_theta = theta - odom_theta;

   while (adjustment_theta < -PI) adjustment_theta += 2*PI;
   while (adjustment_theta >  PI) adjustment_theta -= 2*PI;

   adjustment_x     = x - (odom_x * cos(adjustment_theta) - odom_y * sin(adjustment_theta));
   adjustment_y     = y - (odom_x * sin(adjustment_theta) + odom_y * cos(adjustment_theta));

   /* set the new pose now, so that the next control step does not use the pose from before setpose */

   current_x     = x;
   current_y     = y;
   current_theta = theta;
   while (current_theta < -PI) current_theta += 2*PI;
   while (current_theta >  PI) current_theta -= 2*PI;

   setpose_x     = x;               // centre of the MAX_DISTANCE safety check
   setpose_y     = y;

   if (debug) {
      printf("odom_x,y,theta %f %f %f  adjustment_x, y, theta %f %f %f\n", odom_x, odom_y, odom_theta,
                                                                           adjustment_x,  adjustment_y,  adjustment_theta);
   }
}



/* ================================================================================================================ */
/* TODO 4 (handout Section 3): check the bumper flag in the goto functions                                          */
/*                                                                                                                  */
/*   Call emergencyStop() wherever the robot is being driven, including while the speed ramps up and while it       */
/*   turns in place.  You decide where.                                                                             */
/*   emergencyStop() returns true  =>  return from the goto function (abort this goto command)                      */
/*   Remember: the callback only runs when ros::spinOnce() is called.                                               */
/* ================================================================================================================ */


/******************************************************************************

goToPoseDQ

Use the divide and conquer algorithm to drive the robot to a given pose

*******************************************************************************/

void goToPoseDQ(float x, float y, float theta, locomotionParameterDataType locomotionParameterData, ros::Publisher pub, ros::Rate rate) {

   bool                 debug = false;

   geometry_msgs::Twist msg;

   float                goal_x;
   float                goal_y;
   float                goal_theta;

   float                goal_direction;

   float                position_error;
   float                angle_error;

   float                linear_velocity;
   float                current_linear_velocity = 0;

   int                  number_of_ramp_up_steps = 20;

   int                  mode; // GOING or ORIENTING

   ros::Time            start_time;

   goal_x     = x;
   goal_y     = y;
   goal_theta = theta;

   /* do not move the robot unless the callback has computed a valid pose (Lab 1 TODO 1) */

   if (!waitForOdometry(ODOMETRY_TIMEOUT)) {
      stopRobot(pub);
      return;
   }

   mode = ORIENTING;  // divide and conquer always starts by adjusting the heading

   start_time = ros::Time::now();

   do {

      /* get the current pose */

      ros::spinOnce();      // Dispatch odometry and, in Lab 3, bumper callbacks.
      if (emergencyStop(pub, rate)) return;  // Lab 3 TODO 4: DQ
      if (!motionFeedbackOK(pub)) return;


      position_error = sqrt((goal_x - current_x)*(goal_x - current_x) +
                            (goal_y - current_y)*(goal_y - current_y));

      if (position_error <= locomotionParameterData.position_tolerance) break;  // goal position reached

      if (outsideWorkspace()) {   // safety: a wrong pose (Lab 1 TODO 1) could send the robot away
         stopRobot(pub);
         printf("Error: the robot is more than %3.1f m from its setpose position; robot stopped, program ended\n", MAX_DISTANCE);
         exit(1);
      }

      goal_direction = atan2((goal_y - current_y),(goal_x - current_x));
      angle_error = goal_direction - current_theta;

      /* The absolute error in direction can not be greater than Pi because the robot can rotate in two directions,             */
      /* positive and negative. Thus it can eliminate any angular error by rotating Pi radians or less in the correct direction */
      /* If the difference in directions is greater than +Pi, subtract  2 Pi; if it is less than -Pi, add 2 Pi                  */

      if (angle_error > PI) {
         angle_error = angle_error - 2 * PI;
      }
      else if (angle_error < -PI) {
         angle_error = angle_error + 2 * PI;
      }

      if (((mode == ORIENTING) && (fabs(angle_error) > locomotionParameterData.angle_tolerance_orienting)) ||  // low angular tolerance when orienting to get the best initial heading
          ((mode == GOING)     && (fabs(angle_error) > locomotionParameterData.angle_tolerance_going)) ) {     // high angular tolerance when going so we don't have to correct the heading too often

         /* if the robot is not oriented correctly, adjust the heading */

         if (debug) printf("Orienting\n");

         mode = ORIENTING;  // reset mode from GOING to ORIENTING to ensure we use the lower angular tolerance when reorienting

         /* set linear and angular velocities, taking care not to use values that exceed maximum values */
         /* or use values that are less than minimum values needed to produce a response in the robot   */

         msg.linear.x  = 0;
         msg.angular.z = limitVelocity(locomotionParameterData.angle_gain_dq * angle_error,
                                       locomotionParameterData.min_angular_velocity,
                                       locomotionParameterData.max_angular_velocity);

         current_linear_velocity = 0;  // the robot has stopped going forward, so ramp up again when going
      }
      else {

         mode = GOING;

         /* if the robot has not reached the goal, adjust the distance */

         if (debug) printf("Going\n");

         /* set linear and angular velocities, taking care not to use values that exceed maximum values */
         /* or use values that are less than minimum values needed to produce a response in the robot   */

         linear_velocity = limitVelocity(locomotionParameterData.position_gain_dq * position_error,
                                         locomotionParameterData.min_linear_velocity,
                                         locomotionParameterData.max_linear_velocity);

         /* if stopped, ramp up to the required velocity ... don't attempt an infinite acceleration to the required velocity */

         if (current_linear_velocity == 0) {

            for (int i=1; i < number_of_ramp_up_steps && ros::ok(); i++) {
               ros::spinOnce();
               if (emergencyStop(pub, rate)) return;  // Lab 3 TODO 4: ramp
               if (!motionFeedbackOK(pub)) return;


               msg.linear.x = (float) linear_velocity * ((float) i / (float) number_of_ramp_up_steps);
               msg.angular.z = 0;

               if (debug) {
                  printf("Ramping up velocity\n");
                  printf("Error:                %5.3f, %5.3f\n", position_error, angle_error);
                  printf("velocity command:     %5.3f, %5.3f\n", msg.linear.x, msg.angular.z);
               }

               if (!ros::ok()) { stopRobot(pub); return; }

               pub.publish(msg);              // Publish the message

               rate.sleep();                  // Wait until it's time for another iteration
            }
            current_linear_velocity = linear_velocity;
         }

         msg.linear.x  = linear_velocity;
         msg.angular.z = 0;
      }

      if (debug) {
         printf("Error:                %5.3f, %5.3f\n", position_error, angle_error);
         printf("velocity command:     %5.3f, %5.3f\n\n", msg.linear.x, msg.angular.z);
      }

      if (!ros::ok()) { stopRobot(pub); return; }

      pub.publish(msg);              // Publish the message

      rate.sleep(); // Wait until it's time for another iteration

   } while (ros::ok() && (ros::Time::now() - start_time).toSec() < GOAL_TIMEOUT);

   stopRobot(pub);

   /* timed out (or Ctrl+C): the robot has stopped; go on to the next command */

   if (position_error > locomotionParameterData.position_tolerance) {
      if (ros::ok()) printf("Error: goal position (%5.3f, %5.3f) not reached within %3.0f s; robot stopped\n",
                            goal_x, goal_y, GOAL_TIMEOUT);
      return;
   }

   /* the robot has reached the destination so             */
   /* adjust the orientation to match the goal orientation */

   rotateToGoalOrientation(goal_theta, locomotionParameterData.angle_gain_dq, locomotionParameterData, pub, rate);

   stopRobot(pub);
}



/**********************************************************************************************************************

goToPoseMIMO1

Use the MIMO algorithm to drive the robot to a given position and then adjust orientation to achieve the required  pose

***********************************************************************************************************************/

void goToPoseMIMO1(float x, float y, float theta, locomotionParameterDataType locomotionParameterData, ros::Publisher pub, ros::Rate rate) {

   bool                 debug = false;

   geometry_msgs::Twist msg;

   float                goal_x;
   float                goal_y;
   float                goal_theta;

   float                goal_direction;

   float                position_error;
   float                angle_error;

   float                angular_velocity;
   float                linear_velocity;

   float                current_linear_velocity = 0;

   int                  number_of_ramp_up_steps = 20;

   ros::Time            start_time;

   goal_x     = x;
   goal_y     = y;
   goal_theta = theta;

   /* do not move the robot unless the callback has computed a valid pose (Lab 1 TODO 1) */

   if (!waitForOdometry(ODOMETRY_TIMEOUT)) {
      stopRobot(pub);
      return;
   }

   start_time = ros::Time::now();

   do {

      /* get the current pose */

      ros::spinOnce();      // Dispatch callbacks before computing the next command.
      if (emergencyStop(pub, rate)) return;  // Lab 3 TODO 4: MIMO
      if (!motionFeedbackOK(pub)) return;


      position_error = sqrt((goal_x - current_x)*(goal_x - current_x) +
                            (goal_y - current_y)*(goal_y - current_y));

      if (position_error <= locomotionParameterData.position_tolerance) break;  // goal position reached

      if (outsideWorkspace()) {   // safety: a wrong pose (Lab 1 TODO 1) could send the robot away
         stopRobot(pub);
         printf("Error: the robot is more than %3.1f m from its setpose position; robot stopped, program ended\n", MAX_DISTANCE);
         exit(1);
      }

      goal_direction = atan2((goal_y - current_y),(goal_x - current_x));
      angle_error = goal_direction - current_theta;

      /* The absolute error in direction can not be greater than Pi because the robot can rotate in two directions,            */
      /* positive and negative. Thus it can eliminate any angular error by rotating Pi radians or less in the correct direction */
      /* If the difference in directions is greater than +Pi, subtract  2 Pi; if it is less than -Pi, add 2 Pi                 */

      if (angle_error > PI) {
         angle_error = angle_error - 2 * PI;
      }
      else if (angle_error < -PI) {
         angle_error = angle_error + 2 * PI;
      }

      /* set linear and angular velocities, taking care not to use values that exceed maximum values */
      /* or use values that are less than minimum values needed to produce a response in the robot   */

      angular_velocity = limitVelocity(locomotionParameterData.angle_gain_mimo * angle_error,
                                       locomotionParameterData.min_angular_velocity,
                                       locomotionParameterData.max_angular_velocity);

      linear_velocity  = limitVelocity(locomotionParameterData.position_gain_mimo * position_error,
                                       locomotionParameterData.min_linear_velocity,
                                       locomotionParameterData.max_linear_velocity);

      /* if currently stopped, ramp up to the required velocity ... don't attempt an infinite acceleration to the required velocity */

      if (current_linear_velocity == 0) {

         for (int i=1; i < number_of_ramp_up_steps && ros::ok(); i++) {
            ros::spinOnce();
            if (emergencyStop(pub, rate)) return;  // Lab 3 TODO 4: ramp
            if (!motionFeedbackOK(pub)) return;


            msg.linear.x = (float) linear_velocity * ((float) i / (float) number_of_ramp_up_steps);
            msg.angular.z = 0;

            if (debug) {
               printf("Ramping up velocity\n");
               printf("Error:                %5.3f, %5.3f\n", position_error, angle_error);
               printf("velocity command:     %5.3f, %5.3f\n\n", msg.linear.x, msg.angular.z);
            }

            if (!ros::ok()) { stopRobot(pub); return; }

            pub.publish(msg);              // Publish the message

            rate.sleep();                  // Wait until it's time for another iteration
         }
         current_linear_velocity = linear_velocity;
      }

      msg.linear.x  = linear_velocity;
      msg.angular.z = angular_velocity;

      if (debug) {
         printf("Going\n");
         printf("Error:                %5.3f, %5.3f\n", position_error, angle_error);
         printf("velocity command:     %5.3f, %5.3f\n\n", msg.linear.x, msg.angular.z);
      }

      if (!ros::ok()) { stopRobot(pub); return; }

      pub.publish(msg);              // Publish the message

      rate.sleep(); // Wait until it's time for another iteration

   } while (ros::ok() && (ros::Time::now() - start_time).toSec() < GOAL_TIMEOUT);

   stopRobot(pub);

   /* timed out (or Ctrl+C): the robot has stopped; go on to the next command */

   if (position_error > locomotionParameterData.position_tolerance) {
      if (ros::ok()) printf("Error: goal position (%5.3f, %5.3f) not reached within %3.0f s; robot stopped\n",
                            goal_x, goal_y, GOAL_TIMEOUT);
      return;
   }

   /* the robot has reached the destination so             */
   /* adjust the orientation to match the goal orientation */

   rotateToGoalOrientation(goal_theta, locomotionParameterData.angle_gain_mimo, locomotionParameterData, pub, rate);

   stopRobot(pub);
}



/******************************************************************************

outsideWorkspace

Safety check: return true if the robot is more than MAX_DISTANCE from the
position registered by the last setpose command

*******************************************************************************/

bool outsideWorkspace() {

   return sqrt((current_x - setpose_x)*(current_x - setpose_x) +
               (current_y - setpose_y)*(current_y - setpose_y)) > MAX_DISTANCE;
}



/******************************************************************************

bumperMessageReceived

Callback function, executed each time a new bumper message arrives;
records that one of the front contact bumpers has been pressed

*******************************************************************************/

/* ================================================================================================================ */
/* TODO 2 (handout Section 2): callback for the bumper topic                                                        */
/*                                                                                                                  */
/* 1. Write bumperMessageReceived(const create_msgs::Bumper& msg):                                                  */
/*      msg.is_left_pressed or msg.is_right_pressed  =>  set a global flag, e.g. bool bumper_pressed = true         */
/* 2. Declare it in foyedira.h.                                                                                    */
/* 3. Subscribe to the bumper topic in foyediraApplication.cpp.                                                    */
/* ================================================================================================================ */


// Lab 3 TODO 2: latch a contact until emergencyStop has handled it.
// A release message must not erase a short contact before the controller sees it.
void bumperMessageReceived(const create_msgs::Bumper& msg) {
   if (msg.is_left_pressed || msg.is_right_pressed) bumper_pressed = true;
}




/******************************************************************************

emergencyStop

If a front bumper has been pressed: stop, reverse for a short period of time,
stop again, clear the bumper flag and return true so that the caller aborts the
current goto command. Otherwise return false.

*******************************************************************************/

bool emergencyStop(ros::Publisher pub, ros::Rate rate) {
   // Lab 3 TODO 3: true tells the caller to abandon the current goal.
   if (!bumper_pressed) return false;
   ROS_WARN("Front bumper: aborting this goal, stopping, then reversing");
   stopRobot(pub);
   geometry_msgs::Twist msg;
   const ros::WallTime start = ros::WallTime::now();
   while (ros::ok() && (ros::WallTime::now() - start).toSec() < BUMPER_REVERSE_DURATION_S) {
      ros::spinOnce();  // Keep odometry and bumper messages flowing during recovery.
      if (!motionFeedbackOK(pub)) break;
      msg.linear.x = BUMPER_REVERSE_SPEED_MPS;  // fixed, timed recovery
      msg.angular.z = 0.0;
      pub.publish(msg);
      rate.sleep();
   }
   stopRobot(pub);
   bumper_pressed = false;
   return true;
}


/******************************************************************************

stopRobot

Publish a zero-velocity command so that the robot stops

*******************************************************************************/

void stopRobot(ros::Publisher pub) {

   geometry_msgs::Twist msg;          // all fields are zero when constructed

   pub.publish(msg);

   ros::Duration(0.1).sleep();        // give the message time to be sent before the program continues or exits
}



/*=======================================================*/
/* Utility functions                                     */
/*=======================================================*/

/* return the sign of a number as +1, -1, or 0 for zero (so that a zero velocity command stays zero) */

int signnum(float x) {
  if (x > 0.0) return 1;
  if (x < 0.0) return -1;
  return 0;
}

void display_error_and_exit(char error_message[]) {
   printf("%s\n", error_message);
   printf("Hit any key to continue >>");
   getchar();
   exit(1);
}

void prompt_and_exit(int status) {
   printf("Press any key to terminate the program ... \n");
   getchar();
   exit(status);
}

void prompt_and_continue() {
   printf("Press any key to continue ... \n");
   getchar();
}


void print_message_to_file(FILE *fp, char message[]) {
   fprintf(fp,"The message is: %s\n", message);
}


// Additional guard beyond the TODOs: stop if odometry messages stop arriving.
// This measures callback age, not the age of the underlying wheel measurements.
bool motionFeedbackOK(ros::Publisher pub) {
   if (!ros::ok()) { stopRobot(pub); return false; }
   if (!odometry_received ||
       (ros::WallTime::now() - last_odometry_time).toSec() > 1.0) {
      stopRobot(pub);
      ROS_ERROR("Odometry stopped arriving for >1 s; exercise ended");
      ros::shutdown();
      return false;
   }
   if (outsideWorkspace()) {
      stopRobot(pub);
      ROS_ERROR("Robot is more than 3 m from setpose; exercise ended");
      ros::shutdown();
      return false;
   }
   return true;
}

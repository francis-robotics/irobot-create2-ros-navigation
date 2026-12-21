/* Completed Lab 2 version for foyedira. Lab 1 functions are filled in;
   original TODO comments are retained as references to the handout. */
#pragma once
/*******************************************************************************************************************
*
*   Lab Exercise 2: goToPose for the iRobot Create 2 mobile robot
*
*   Implementation of the divide-and-conquer go-to-pose algorithm (goto1)
*   and the MIMO go-to-pose algorithm (goto2) on the iRobot Create 2 mobile robot
*
*   This is the interface file.
*   For documentation, please see the application file
*
*   David Vernon
*   1 November 2021
*
*   Audit Trail
*   -----------
*   19 October 2026  Dev Rawal: updated for Fall 2026; removed unused includes; declarations for the student
*                    tasks and the safety checks.
*   19 October 2026  Dev Rawal: Lab Exercise 2 (students copy in their Lab 1 code); TODO 2 waypoint flag.
*
*******************************************************************************************************************/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <cmath>
#include <ctype.h>
#include <unistd.h>                     // for sleep()
#include <iostream>
#include <ros/ros.h>
#include <ros/package.h>
#include <geometry_msgs/Twist.h>        // For geometry_msgs::Twist
#include <nav_msgs/Odometry.h>          // For nav_msgs::Odometry
#include <iomanip>                      // for std::setprecision and std::fixed

using namespace std;

#define ROS_PACKAGE_NAME    "lab2"
#define PI 3.14159265

/***************************************************************************************************************************

   Definitions for reading locomotion parameter data

****************************************************************************************************************************/

#define MAX_FILENAME_LENGTH 200
#define STRING_LENGTH       200
#define KEY_LENGTH           40
#define NUMBER_OF_KEYS       11
#define GOING                 0  // used to switch between angle_tolerance_going and angle_tolerance_orienting
#define ORIENTING             1

#define ODOMETRY_TIMEOUT    5.0  // seconds to wait for the first odometry message before giving up
#define GOAL_TIMEOUT      120.0  // seconds allowed to reach a goal before the robot is stopped (then the next command)

#define MAX_DISTANCE        3.0  // metres; the robot is stopped if it gets further than this from its setpose position

typedef char keyword[KEY_LENGTH];

struct locomotionParameterDataType {
   float position_tolerance;                            // m
   float angle_tolerance_orienting;                     // radians
   float angle_tolerance_going;                         // radians
   float position_gain_dq;
   float angle_gain_dq;
   float position_gain_mimo;
   float angle_gain_mimo;
   float min_linear_velocity;                           // m/s       ... from calibration; less than this and the motors are not actuated
   float max_linear_velocity;                           // m/s       ... see "Commanding your Create" on  https://github.com/AutonomyLab/create_robot
   float min_angular_velocity;                          // radians/s ... from calibration; less than this and the motors are not actuated
   float max_angular_velocity;                          // radians/s ... see "Commanding your Create" on  https://github.com/AutonomyLab/create_robot
};


/* Callback function, executed each time a new message arrives on the odom topic (Lab 1 TODO 1) */

void  odomMessageReceived(const nav_msgs::Odometry& msg);

/* Velocity limits and final reorientation (Lab 1 TODO 2 and Lab 1 TODO 3) */

float limitVelocity          (float velocity, float min_velocity, float max_velocity);
void  rotateToGoalOrientation(float theta, float angle_gain, locomotionParameterDataType locomotionParameterData, ros::Publisher pub, ros::Rate rate);

/* Supplied functions */

void  readLocomotionParameterData(char filename[], struct locomotionParameterDataType *locomotionParameterData);
void  findMinimumVelocities(ros::Publisher pub, ros::Rate rate, float max_linear_velocity,  float max_angular_velocity);
bool  waitForOdometry(float timeout);
void  setOdometryPose(float x, float y, float theta);
void  goToPoseDQ     (float x, float y, float theta, locomotionParameterDataType locomotionParameterData, ros::Publisher pub, ros::Rate rate);

/* TODO 2: add the waypoint parameter to the declaration of goToPoseMIMO1() */

void  goToPoseMIMO1  (float x, float y, float theta, locomotionParameterDataType locomotionParameterData, ros::Publisher pub, ros::Rate rate, bool waypoint);

void  stopRobot      (ros::Publisher pub);
bool  outsideWorkspace();

/* Utility functions */

int   signnum(float x);
void  display_error_and_exit(char error_message[]);
void  prompt_and_exit(int status);
void  prompt_and_continue();
void  print_message_to_file(FILE *fp, char message[]);

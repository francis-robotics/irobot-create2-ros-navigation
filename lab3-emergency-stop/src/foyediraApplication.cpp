/* Completed Lab 3 for foyedira. Original TODO comments identify the handout tasks.
   Uses the working Lab 1 pose/limiter/rotation logic, with bumper checks added. */
/*******************************************************************************************************************
*
*   Lab Exercise 3: Emergency stop for the iRobot Create 2 mobile robot
*   -------------------------------------------------------------------
*
*   Make the robot stop when one of the front bumpers hits something, abort the current goto command, reverse for
*   a short period of time, and then continue with the next goto command.
*
*   This program extends the Lab Exercise 1 software. It reads goToPoseCreateInput.txt from the data directory of
*   the lab3 package. The first line contains the name of the locomotion parameter file (also in the data
*   directory). The remainder of the file contains a sequence of commands, one command per line.
*
*      setpose x y theta   register the current pose of the robot as (x, y, theta); the robot does not move
*      goto1   x y theta   drive to the pose using the divide and conquer algorithm
*      goto2   x y theta   drive to the pose using the MIMO algorithm
*
*   Poses are in metres and radians. Copy your 1.2 m square from Lab Exercise 1 into the input file (Lab 1 TODO 4)
*   and test the emergency stop in the order of handout Section 3 (bumper by hand first, then an obstacle).
*
*   The current robot pose is sensed by subscribing to the odom topic and the state of the bumpers by subscribing to
*   the bumper topic. The robot is driven by publishing velocity commands on the cmd_vel topic.
*
*
*   Student tasks
*   -------------
*   Before you start: copy your own Lab Exercise 1 code into foyediraImplementation.cpp where it says
*   "Lab 1 TODO n: paste your code here" (TODO 1 odomMessageReceived(), TODO 2 limitVelocity(),
*   TODO 3 rotateToGoalOrientation()) and your square into data/goToPoseCreateInput.txt (Lab 1 TODO 4).
*
*   TODO 1  create_msgs                CMakeLists.txt, package.xml, foyedira.h   dependency and #include
*   TODO 2  bumperMessageReceived()    foyediraImplementation.cpp (callback, flag), foyedira.h (declaration),
*                                      foyediraApplication.cpp (subscriber)
*   TODO 3  emergencyStop()            foyediraImplementation.cpp   stop, reverse, stop, reset the flag
*   TODO 4  abort the goto command     foyediraImplementation.cpp   monitor the flag in the goto functions
*
*   Each TODO is marked in the code with a description of what is required, followed by
*   "TODO n: write your code here".  For TODO 4 you decide where in the goto functions to check the flag.
*   Your Lab Exercise 1 code goes where it says "Lab 1 TODO n: paste your code here"; until it is there, the
*   robot will not move.
*
*
*   Run with:  roslaunch create_bringup create_2.launch   (first terminal)
*              rosrun lab3 foyedira                      (second terminal)
*
*
*   David Vernon
*   1 November 2021
*
*   Audit Trail
*   -----------
*   19 October 2026  Dev Rawal: Lab Exercise 3 for Fall 2026 (students copy in their Lab 1 code and square).
*
*******************************************************************************************************************/

#include <lab3/foyedira.h>

// Completed reference implementation for foyedira.
// Original task descriptions below are retained for study; see the accompanying guide.


int main(int argc, char **argv) {

   bool                 debug = true;

   FILE                 *fp_in;
   std::string          packagedir;
   char                 input_filename[MAX_FILENAME_LENGTH]                 = "goToPoseCreateInput.txt";
   char                 locomotion_parameter_filename[MAX_FILENAME_LENGTH]  = "";
   char                 path_and_input_filename[MAX_FILENAME_LENGTH]        = "";
   int                  number_of_fields;

   float                x;
   float                y;
   float                theta;

   float                publish_rate         = 20;    // rate at which cmd_vel commands are published

   char                 command[10];

   struct locomotionParameterDataType locomotionParameterData;


   /* Initialize the ROS system and become a node */
   /* ------------------------------------------- */

   ros::init(argc, argv, "foyedira"); // Initialize the ROS system
   ros::NodeHandle nh;                // Become a node


   /* Create a subscriber object for the odom topic */
   /* --------------------------------------------- */

   if (debug) printf("Subscribing to odom\n");
   ros::Subscriber sub = nh.subscribe("odom", 1000, &odomMessageReceived);
   ros::Subscriber bumper_sub = nh.subscribe("bumper", 1000, &bumperMessageReceived); // TODO 2


   /* Create a subscriber object for the bumper topic (emergency stop)            */
   /* TODO 2: subscribe to the bumper topic and register bumperMessageReceived()  */
   /* --------------------------------------------------------------------------- */

   /* Lab 3 TODO 2 completed: subscriber is registered above. */

   /* Create a publisher object for velocity commands */
   /* ----------------------------------------------- */

   if (debug) printf("publishing to cmd_vel\n");
   ros::Publisher  pub = nh.advertise<geometry_msgs::Twist>("cmd_vel", 1);
   ros::Rate rate(publish_rate); // Publish  at this rate (in Hz)  until the node is shut down


   /* construct the full path and filename */
   /* ------------------------------------ */

   packagedir = ros::package::getPath(ROS_PACKAGE_NAME); // get the package directory

   if (debug) cout << "Package directory: " << packagedir << endl;

   strcat(path_and_input_filename, packagedir.c_str());
   strcat(path_and_input_filename, "/data/");
   strcat(path_and_input_filename, input_filename);

   if (debug) printf("Input file is  %s\n",path_and_input_filename);

   /* open the input file */

   if ((fp_in = fopen(path_and_input_filename,"r")) == 0) {
      printf("Error: can't open %s\n",path_and_input_filename);
      prompt_and_exit(1);
   }


   /* get the locomotion parameter data */
   /* --------------------------------- */

   if (fscanf(fp_in, "%99s", locomotion_parameter_filename) != 1) {  // read the locomotion parameter data filename
      printf("Fatal error: unable to read the locomotion parameter filename\n");
      prompt_and_exit(1);
   }
   if (debug) printf("Locomotion parameter filename %s\n", locomotion_parameter_filename);

   strcpy(path_and_input_filename, packagedir.c_str());
   strcat(path_and_input_filename, "/data/");
   strcat(path_and_input_filename, locomotion_parameter_filename);

   if (debug) printf("Locomotion parameter file is  %s\n",path_and_input_filename);

   readLocomotionParameterData(path_and_input_filename, &locomotionParameterData);

   if (debug) {
      printf("POSITION_TOLERANCE:        %f\n",locomotionParameterData.position_tolerance);
      printf("ANGLE_TOLERANCE_ORIENTING: %f\n",locomotionParameterData.angle_tolerance_orienting);
      printf("ANGLE_TOLERANCE_GOING:     %f\n",locomotionParameterData.angle_tolerance_going);
      printf("POSITION_GAIN_DQ:          %f\n",locomotionParameterData.position_gain_dq);
      printf("ANGLE_GAIN_DQ:             %f\n",locomotionParameterData.angle_gain_dq);
      printf("POSITION_GAIN_MIMO:        %f\n",locomotionParameterData.position_gain_mimo);
      printf("ANGLE_GAIN_MIMO:           %f\n",locomotionParameterData.angle_gain_mimo);
      printf("MIN_LINEAR_VELOCITY:       %f\n",locomotionParameterData.min_linear_velocity);
      printf("MAX_LINEAR_VELOCITY:       %f\n",locomotionParameterData.max_linear_velocity);
      printf("MIN_ANGULAR_VELOCITY:      %f\n",locomotionParameterData.min_angular_velocity);
      printf("MAX_ANGULAR_VELOCITY:      %f\n",locomotionParameterData.max_angular_velocity);
   }

   /* optional: find the minimum linear and angular velocities that produce a robot movement */
   /*           this function is called only when calibrating the software                   */

   // findMinimumVelocities(pub, rate, locomotionParameterData.max_linear_velocity, locomotionParameterData.max_angular_velocity);


   /* process each command in the input file                                                         */
   /* Lab 1 TODO 4: copy your 1.2 m square into data/goToPoseCreateInput.txt (test order: handout Section 3) */
   /* ---------------------------------------------------------------------------------------------- */

   number_of_fields = fscanf(fp_in, "%9s %f %f %f", command, &x, &y, &theta);

   while ((number_of_fields != EOF) && ros::ok()) {

      if (number_of_fields != 4) {
         printf("Error: each command must have four fields: setpose, goto1, or goto2 followed by x y theta\n");
         break;
      }

      if (debug) {
         printf("Input data: %s %f %f %f\n", command, x, y, theta);
      }

      if (strcmp(command, "setpose")==0) {

         /* initialize the odometry values to the initial pose of the robot */

         setOdometryPose(x, y, theta);

      }
      else if (strcmp(command, "goto1")==0) {

         /* use the divide and conquer algorithm to drive the robot to the required pose */

         goToPoseDQ(x, y, theta, locomotionParameterData, pub, rate);

      }
      else if (strcmp(command, "goto2")==0) {

         /* use the MIMO algorithm to drive the robot to the required position and then reorient the robot to the required pose */

         goToPoseMIMO1(x, y, theta, locomotionParameterData, pub, rate);

      }
      else {
         printf("Error: unknown command %s; command ignored\n", command);
      }

      /* prompt user to continue between commands */

      //prompt_and_continue();

      number_of_fields = fscanf(fp_in, "%9s %f %f %f", command, &x, &y, &theta);
   }

   fclose(fp_in);

   stopRobot(pub);  // make sure the robot is stationary when the program ends

   return 0;
}

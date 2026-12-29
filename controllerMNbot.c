/**
 * \mainpage MNbot: An Autonomous "Wall Follower"
 * <b style="color: #2E8B57;">Students:</b> Panait Mara and Breje Nora Alexandra <br>
 * <b style="color: #2E8B57;">Group:</b> 30311 <br>
 * <b style="color: #2E8B57;">Platform:</b> Webots <br>
 * <b style="color: #2E8B57;">Language:</b> C
 * * \section intro 1. Introduction and Objective
 * This project aims to program an e-puck mobile robot to navigate autonomously within a maze using 
 * the right-hand rule and to identify a final visual objective: a blue box
 * * <b style="color: #2E8B57;">The specific objectives of the algorithm are:</b><br>
 * <b>Maze Navigation:</b> Utilizing the "Wall Follower" technique (specifically the right-hand rule) to traverse the route without collisions<br>
 * <b>Target Detection:</b> Identifying a blue box using the integrated video camera<br>
 * <b>Stopping at Target:</b> Automatically stopping the motors when the objective is detected at a very close range (occupying almost the entire field of view)
 * * \section sys_arch 2. System Architecture
 * \subsection hardware 2.1. Simulated Hardware (E-puck Robot)
 * The e-puck robot is configured with the following active peripherals:<br>
 * <b style="color: #2E8B57;">Motors (Actuators):</b> Left and right wheel motors for differential drive<br>
 * <b style="color: #2E8B57;">Distance Sensors (Proximity):</b><br>
 * <i>ps0 (Front):</i> Used for frontal collision avoidance<br>
 * <i>ps2 (Right Lateral):</i> Used for maintaining reference relative to the wall<br>
 * <b style="color: #2E8B57;">Video Camera:</b> Front-mounted, activated at every simulation step (TIME_STEP 64) for image processing
 * * \subsection constants 2.2. Constants and Global Variables
 * <b style="color: #2E8B57;">TIME_STEP 64:</b> The update frequency for the sensors and the control loop<br>
 * <b style="color: #2E8B57;">MAX_SPEED 6.28:</b> The maximum angular speed of the wheels<br>
 * <i>threshold_wall 80.0:</i> The threshold value for the distance sensors to confirm the presence of an obstacle
 * * \subsection scene 2.3. Scene and Simulation Environment Description
 * The simulation environment was constructed manually within the Webots interface, utilizing the standard RectangleArena node.
 * * \image html topview.png "Figure 1: Top View of the Custom Maze" width=600px
 * * <b style="color: #2E8B57;">Scene Components:</b><br>
 * <b style="color: #2E8B57;">1. Maze Configuration:</b><br>
 * We utilized Wooden Box objects (wooden crates) positioned manually using Translation and Rotation fields.
 * <i>Design Challenge:</i> The wood texture presented a challenge for image processing (shades of red/orange), so we changed the target to blue.
 * \image html cuti.png "Detail: Wooden box maze walls" width=500px
 * * <b style="color: #2E8B57;">2. Visual Markers (Start and Stop):</b><br>
 * <b>Start Zone:</b> Marked by a Green Cone at the maze entrance<br>
 * <b>End Zone:</b> Marked by a Red Cone delimiting the route end
 * * <b>Execution Flow:</b>
 * \image html inceput.png "Start: Robot initiates navigation following the RIGHT wall throughout the maze" width=600px
 * \image html final.png "Finish: Robot identifies the blue box, stops motors, and outputs 'STOP! Blue target detected'" width=600px
 * \image html conuri.png "Detail: Markers" width=400px
 * * \section target 3. The Final Target
 * To achieve the stop function, we created a specific object of type `Solid`.<br>
 * <b style="color: #2E8B57;">Structure:</b> Attached a `Shape` (Box) and defined a `BoundingObject` for physical detection<br>
 * <b style="color: #2E8B57;">Color:</b> Appearance set to <b style="color: blue;">BLUE</b> (r:0, g:0, b:1) to maximize contrast against brown walls
 * \image html cutiealbastra.png "Visualization of the Blue Target" width=500px
 * \image html solidcutie.png "Solid Node Properties (Scene Tree)" width=400px
 * * \section algo 4. Algorithm Description
 * The code is structured within an infinite while loop executing the following steps:
 * * <b style="color: #2E8B57;">A. Stop State Management</b><br>
 * We implemented a boolean state variable: `robot_stopped`. Once the robot detects the target, this becomes true, forcing speeds to 0.0.
 * * <b style="color: #2E8B57;">B. Image Processing (Blue Color Detection)</b><br>
 * The robot analyzes the horizontal line across the middle of the image. It checks if the Blue (B) component is dominant using the formula:
 * \code
 * if (b > r + 15 && b > g + 15 && b > 60)
 * \endcode
 * This ensures the pixel is clearly blue, eliminating noise.
 * <br><b style="color: #2E8B57;">Stop Condition:</b> If blue pixels exceed `width / 1.05` (95% of image), the robot stops and prints "STOP am detectat cutia albastra".
 * * <b style="color: #2E8B57;">C. Navigation (Wall Follower - Right-Hand Rule)</b><br>
 * If target is not detected, it uses sensors `ps0` and `ps2`:<br>
 * <b>Case 1: Frontal Obstacle:</b> Pivot left (Left: -0.3, Right: 0.3)<br>
 * <b>Case 2: Loss of Right Wall:</b> Wide turn right (Left: 0.5, Right: 0.1)<br>
 * <b>Case 3: Normal Navigation:</b> Move forward (Left: 0.5, Right: 0.5)
 * * \section concl 5. Conclusions
 * The algorithm successfully solves the problem. The use of distance sensors allows collision-free traversal, while the camera adds intelligence for recognizing the specific destination.
 * * \htmlonly
 * <br><hr>
 * <div style="text-align: center; margin-top: 30px; margin-bottom: 50px;">
 * <h3 style="color: #2E8B57;">Full Technical Documentation</h3>
 * <p>For diagrams, detailed setup, and analysis, please download the PDF report.</p>
 * <a href="documentatie_final.pdf" target="_blank" style="
 * background-color: #2E8B57;
 * color: white;
 * padding: 15px 32px;
 * text-align: center;
 * text-decoration: none;
 * display: inline-block;
 * font-size: 16px;
 * font-weight: bold;
 * border-radius: 8px;
 * box-shadow: 0 4px 6px rgba(0,0,0,0.1);
 * transition: background-color 0.3s;">
 * DOWNLOAD PDF DOCUMENTATION
 * </a>
 * </div>
 * \endhtmlonly
 */

/*
 * File: controllerMNbot.c
 */
 
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <webots/camera.h>
#include <stdio.h>
#include <stdbool.h> 

#define TIME_STEP 64
#define MAX_SPEED 6.28

int main(int argc, char **argv) {
  wb_robot_init();

  // --- MOTORS ---
  WbDeviceTag left_motor = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  // --- DISTANCE SENSORS ---
  WbDeviceTag ds_front = wb_robot_get_device("ps0");
  WbDeviceTag ds_right = wb_robot_get_device("ps2");
  wb_distance_sensor_enable(ds_front, TIME_STEP);
  wb_distance_sensor_enable(ds_right, TIME_STEP);

  // --- CAMERA ---
  WbDeviceTag cam = wb_robot_get_device("camera");
  wb_camera_enable(cam, TIME_STEP);

  double threshold_wall = 80.0; 
  
  
  bool robot_oprit = false; 

  while (wb_robot_step(TIME_STEP) != -1) {
    
   
    if (robot_oprit) {
        wb_motor_set_velocity(left_motor, 0.0);
        wb_motor_set_velocity(right_motor, 0.0);
        continue; 
    }

    // 1. SENSOR READING
    double front_val = wb_distance_sensor_get_value(ds_front);
    double right_val = wb_distance_sensor_get_value(ds_right);

    // 2. CAMERA ANALYSIS
    const unsigned char *image = wb_camera_get_image(cam);
    int width = wb_camera_get_width(cam);
    int height = wb_camera_get_height(cam);
    
    int blue_pixel_count = 0;
    int y = height / 2; 

    for (int x = 0; x < width; x++) {
        int r = wb_camera_image_get_red(image, width, x, y);
        int g = wb_camera_image_get_green(image, width, x, y);
        int b = wb_camera_image_get_blue(image, width, x, y);

        if (b > r + 15 && b > g + 15 && b > 60) {
            blue_pixel_count++;
        }
    }

    double left_speed = 0.0;
    double right_speed = 0.0;

    // --- DISTANCE CHECK ---
  
    if (blue_pixel_count > width / 1.05 ) {
        
        printf("STOP am detectat cutia albastra\n");
        
     
        robot_oprit = true; 
        
        left_speed = 0.0;
        right_speed = 0.0;
    } 
    else {
        // --- NAVIGATION LOGIC ---
        bool wall_in_front = front_val > threshold_wall;
        bool wall_on_right = right_val > threshold_wall;

        if (wall_in_front) {
            left_speed = -0.3 * MAX_SPEED;
            right_speed = 0.3 * MAX_SPEED;
        } 
        else if (!wall_on_right) {
            left_speed = 0.5 * MAX_SPEED;
            right_speed = 0.1 * MAX_SPEED;
        } 
        else {
            left_speed = 0.5 * MAX_SPEED;
            right_speed = 0.5 * MAX_SPEED;
        }
    }

    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);
  }

  wb_robot_cleanup();
  return 0;
}
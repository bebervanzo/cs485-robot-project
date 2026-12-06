-Simulaton Testing: Tested the multi-TIAGO using Docker on Ubuntu 22 ROS2 Humble

What Worked: Docker installed successfully
             Docker compose worked
             The TIAGo Docker image downloaded

Problems Found: The 2 robot launcher started Gazebo and RViz, but both TIAGos did not spawn and move at all.

The main errors: Controller manager services were unavailable
                 The Odometry TF frame was missing
                 The robot descriptions were not published correctly
                 Gazebo eventually became unresponsive

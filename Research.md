# PROJ300
Dissertation Project - Biomimetic Hexapod Leg


MakerBase ESP32 Dual FOC Board User Manual:
https://github.com/makerbase-motor/MKS-ESP32FOC/blob/master/User%20Manual/MKS%20ESP32%20FOC%20V1.0%20Manual.pdf

SimpleFOC Libraries:
https://github.com/simplefoc/Arduino-FOC

SimpleFOC Motor Tuning Guide:
https://community.simplefoc.com/t/logical-approach-to-tuning-help-please/2775/5
https://community.simplefoc.com/t/simplefocstudio-2-0-a-tunning-and-configuration-tool/820



Useful Info for Tuning FOC PID:
https://www.solomotorcontrollers.com/blog/pid-tuning/?srsltid=AfmBOoqeS9Stjimck3kVCYt6mrWJewnfs2aqz_hU1sC7TS2q7lfL-pfj

Motors used:
https://iflight-rc.eu/en-gb/products/gm5208-24-gimbal-motor?variant=48379736981769 - Contains Motor Specs



USEFUL TOOLS:
ESPnow - High speed coms between esp devices, use for communication between esp boards.
https://microcontrollerslab.com/esp32-esp-now-tutorial-arduino-ide/

Fusion360 Cycloidal Gear Plotter:
https://github.com/woodenCaliper/CycloidalDrive



TO BE RESEARCHED:
bldc pole pairs and efficiency - Google search needed to explain why specific motors were picked

bldc voltage vs current draw - Google search to explain how voltage-power realtion works for my specific motor
(V = IR, P = IV, P is RPM and Torque; both controled by velocity (v)) - Relationships needed to graph relationship between V-P to determine maximum allowable current draw at any given point. We then use this with (V = IR) to figure out voltage/current limit per moment of actuation.

https://www.researchgate.net/publication/358687621_Kirin_A_Quadruped_Robot_with_High_Payload_Carrying_Capability - Linear Actuator claims high payload-bodyweight ratio (Use for Joint 3?)

https://www.researchgate.net/figure/Conventional-leg-of-a-hexapod-robot-equipped-with-3-degrees-of-freedom-inspired-by-the_fig3_365654058 - Biomimicry Leg?


Gantt Chart:
https://app.teamgantt.com/projects/gantt?ids=4112723
CascadingDeadlines019


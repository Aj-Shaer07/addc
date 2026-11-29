# SAEISS ADDC - Complete Commands & Operations Guide

This document lists all commands to build, simulate, test, and run the ADDC autonomous flight software stack on **Ubuntu 24.04 (ROS 2 Jazzy)**, **Ubuntu 22.04 (ROS 2 Humble)**, and the **Raspberry Pi 4B/5**.

---

## 1. System Setup & Dependencies

### Ubuntu 24.04 LTS (ROS 2 Jazzy) - Laptop & Raspberry Pi
```bash
sudo apt update
sudo apt install -y \
    ros-jazzy-desktop \
    ros-jazzy-mavros \
    ros-jazzy-mavros-msgs \
    ros-jazzy-cv-bridge \
    ros-jazzy-ros-gz \
    python3-colcon-common-extensions \
    python3-pip \
    python3-opencv \
    python3-numpy \
    python3-shapely \
    python3-fastapi \
    python3-uvicorn \
    python3-requests

# Geographic datasets required by MAVROS
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh

# Python MAVLink dependency for GCS script
pip install pymavlink

# Source ROS 2 Jazzy globally
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 2. Workspace Build Commands

```bash
# Navigate to your colcon workspace (e.g. ~/ros2_ws)
cd ~/ros2_ws

# Build the autonomy package
colcon build --symlink-install --packages-select addc_autonomy

# Source the overlay in your terminal
source install/setup.bash
```

---

## 3. Automated Test Execution

### A. Direct Python Unit Tests (SITL / Zero Overhead)
Run these anywhere without running ROS 2 daemons or Gazebo:
```bash
# Vision detection, 4-tier cascade & centroid error test
python3 src/addc/addc_autonomy/test/test_sitl_qr_vision.py

# Path planner, boundary containment & tree obstacle avoidance test
python3 src/addc/addc_autonomy/test/test_sitl_search_grid.py

# HMI REST portal & runner ROI preemption test
python3 src/addc/addc_autonomy/test/test_sitl_roi_preemption.py

# Precision Landing state machine and fallback logic test
python3 src/addc/addc_autonomy/test/test_sitl_precision_landing.py

# Mission Control Orchestrator state machine test
python3 src/addc/addc_autonomy/test/test_sitl_mission_control.py
```

### B. Hardware-In-The-Loop (HITL) Physical Raspberry Pi Tests
Run these strictly on the physical Raspberry Pi while it is connected to the Pixhawk and Arducam.

**1. Vision & Arducam Test**
*(Verifies OpenCV detects the physical QR code through the IMX296 sensor)*
```bash
# Terminal 1: Start the camera driver with GUI
ros2 run addc_autonomy qr_ros --ros-args -p use_sim_time:=false -p enable_debug_window:=true

# Terminal 2: Run the test
python3 src/addc/addc_autonomy/test/test_rpi_camera.py
```

**2. UART Telemetry / Pixhawk Test**
*(Verifies the Pi is receiving MAVLink heartbeats & IMU on `/dev/ttyAMA0`)*
```bash
# Terminal 1: Start MAVROS
ros2 launch mavros apm.launch fcu_url:=/dev/ttyAMA0:921600

# Terminal 2: Run the test
python3 src/addc/addc_autonomy/test/test_rpi_telemetry.py
```

**3. Precision Landing / Visual Servoing Test**
*(Verifies the Canny Edge detector locks onto the physical pad and outputs `cmd_vel`)*
```bash
# Terminal 1: Start the landing node with camera
ros2 run addc_autonomy precision_landing --ros-args -p use_sim_time:=false -p enable_debug_window:=true

# Terminal 2: Run the test
python3 src/addc/addc_autonomy/test/test_rpi_precision_landing.py
```

**4. Ground-to-Air Telemetry Mission Ingestion Test**
*(Verifies the Pi downloads the mission sent from your laptop)*
```bash
# Terminal 1: Start the search node
ros2 run addc_autonomy search_node --ros-args -p use_sim_time:=false

# Terminal 2: Run the test
python3 src/addc/addc_autonomy/test/test_rpi_search_ingestion.py
```

**5. Standalone Search Node Ground Verification (Props OFF Handheld Walk Test)**
*(Proves real GPS, EKF transforms, acceptance radius, and waypoint sequencing on the physical drone before flying)*
```bash
# Terminal 1: Start MAVROS (UART to Pixhawk)
ros2 launch mavros apm.launch fcu_url:=/dev/ttyAMA0:921600

# Terminal 2: Start Search Node
ros2 run addc_autonomy search_node --ros-args -p use_sim_time:=false -p search_altitude:=3.0 -p acceptance_radius:=1.2

# Terminal 3: Monitor search waypoints in real time
ros2 topic echo /addc/search/waypoint

# Terminal 4: Manually activate search
ros2 topic pub --once /addc/search/activate std_msgs/msg/Bool "{data: true}"
```
*(Pick up the drone with Props OFF and walk towards Waypoint 1. As you cross within 1.2m, the node advances to Waypoint 2).*

**6. Standalone Search Flight Test (In the Air - Search Only, No Vision Interference)**
*(Tests real autonomous takeoff to 3.0m, sweeping the entire lawnmower grid in the sky, and auto-returning home upon grid completion)*
```bash
# Terminal 1: Start MAVROS
ros2 launch mavros apm.launch fcu_url:=/dev/ttyAMA0:921600

# Terminal 2: Start Search Planner
ros2 run addc_autonomy search_node --ros-args -p use_sim_time:=false -p search_altitude:=3.0

# Terminal 3: Start Mission Orchestrator (Bypasses vision, dedicates flight to pure search grid)
ros2 run addc_autonomy mission_control --ros-args -p use_sim_time:=false -p search_altitude:=3.0 -p require_vision:=false
```

**7. Tailscale & Flutter HMI Test**
*(Verifies the Android App can hit the Pi over the mesh VPN)*
```bash
# Terminal 1: Start the HMI Bridge
ros2 run addc_autonomy hmi_bridge

# Terminal 2: Run the test
python3 src/addc/addc_autonomy/test/test_rpi_hmi_roi.py
```

**8. Precision Landing Standalone Tests (Bench & In-Flight)**

#### Option A: Bench / Desk Test (Indoor / Handheld with Live HUD Window)
*(Verifies camera initialization, Canny edge detection, green bounding box locking, and PID velocity commands without spinning props)*
```bash
# Terminal 1: Start the Precision Landing node with HUD preview enabled
ros2 run addc_autonomy precision_landing --ros-args -p use_sim_time:=false -p enable_debug_window:=true

# Terminal 2: Manually trigger the landing sequence
ros2 service call /addc/landing/start std_srvs/srv/Trigger

# Terminal 3: Monitor real-time velocity corrections streamed to MAVROS
ros2 topic echo /mavros/setpoint_velocity/cmd_vel
```
* **What to expect:**
  * An OpenCV window titled `"Precision Landing HUD"` opens.
  * Hold the camera over a square pad / sheet of paper.
  * A **green polygon** outlines the pad and a **red crosshair** marks the centroid.
  * Terminal 3 prints real-time `vx` (forward) and `vy` (lateral) velocity setpoints.
  * Move the pad right/left or forward/backward: velocities immediately push opposite to center the error.
  * Cover the camera or remove the pad: Terminal 1 logs `[Landing] Pad not in FOV. Engaging SPIRAL SEARCH.` and commands expanding circular search velocities.

#### Option B: Standalone Flight Test (In the Air - Precision Landing Only)
*(Tests real autonomous centering descent, washout lock, climb-on-loss safety, elevated pad clearance, and automatic touchdown disarm in the sky)*
```bash
# Step 1: Start MAVROS (UART to Pixhawk)
ros2 launch mavros apm.launch fcu_url:=/dev/ttyAMA0:921600

# Step 2: Fly the drone manually in LOITER or ALT_HOLD to ~3.0m altitude over the field.
# Once holding position, flip your RC switch to GUIDED mode.

# Step 3 (Terminal 2): Launch the standalone landing node (headless for flight safety)
ros2 run addc_autonomy precision_landing --ros-args -p use_sim_time:=false -p enable_debug_window:=false

# Step 4 (Terminal 3): Trigger the autonomous landing sequence
ros2 service call /addc/landing/start std_srvs/srv/Trigger
```
* **Autonomous In-Flight Safety Behavior:**
  1. **Align-then-Descend Centering (3.0m):** Drone holds vertical altitude ($vz = 0.0$) until centered over the pad ($|err| \le 0.15$). It descends only when aligned. If wind causes drift ($|err| > 0.35$), descent pauses automatically to re-center.
  2. **Climb-on-Loss Safety (< 1.2m):** If the pad is lost at low altitude ($< 1.2\text{m}$), the drone **does not spiral** near the ground or clip an elevated pad. It automatically climbs vertically back to $2.0\text{m}$ at $+0.35\,\text{m/s}$ to widen its FOV and reacquire before spiraling.
  3. **Search Timeout & Elevated Pad Abort (20s):** If the pad is not visible for 20 seconds, the drone translates **$1.5\text{m}$ away from the elevated pad platform** onto safe, flat ground and executes ArduPilot `LAND` mode to prevent clipping props/legs on the platform.
  4. **Washout Lock (0.5m to 0.25m):** Drone freezes horizontal motion directly over the pad and descends purely vertically to ignore prop-wash dust.
  5. **Touchdown & Disarm (< 0.25m):** Node automatically calls ArduPilot `LAND` mode. ArduPilot's landing detector senses ground contact and disarms all 4 motors cleanly.
* **Safety Takeover:** Keep your RC transmitter in hand. Flipping the flight mode switch back to `LOITER` immediately cancels companion computer control.

---

## 4. Full Pipeline Launch Commands (Gazebo SITL)

To run the full autonomous mission in Gazebo SITL with ArduPilot, open **6 separate terminals**:

**Terminal 1: Start Gazebo Simulator**
```bash
source ~/ros2_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=$HOME/ros2_ws/install/ardupilot_gazebo/share:$HOME/ros2_ws/install/ardupilot_gazebo/share/ardupilot_gazebo/models:$HOME/ros2_ws/src/addc/addc_autonomy/models:${GZ_SIM_RESOURCE_PATH}
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/ardupilot_gazebo/lib/ardupilot_gazebo:${GZ_SIM_SYSTEM_PLUGIN_PATH}
gz sim -r -v 4 ~/ros2_ws/src/addc/addc_autonomy/worlds/addc_arena.world
```
*(Leave this running. It hosts the 3D physics and camera).*

**Terminal 2: Start ArduPilot SITL**
```bash
cd ~/ros2_ws/src/addc
./launch_ardupilot_sitl.sh
```
*(Connects the Pixhawk firmware to Gazebo).*

**Terminal 3: Ground Control Station (GCS) - Generate & Upload Mission**
```bash
cd ~/ros2_ws/src/addc
python3 search_area_setup.py
```
*(A GUI will open. Enter your telemetry connection string (e.g., `tcp:127.0.0.1:5760` for SITL), load your Mission Planner `.poly` boundary, and click "Generate & Upload". This dynamically calculates the optimal FOV-based lawnmower grid and injects it into the Pixhawk).*

**Terminal 4: Launch the ROS 2 Autonomy Stack**
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch addc_autonomy sim_mission.launch.py
```
*(Starts MAVROS, Orchestrator, Search, Vision, Landing, and HMI Bridge. It automatically detects the SITL environment, bypasses physical hardware drivers, and auto-ingests the GPS mission uploaded in Terminal 3).*

**Terminal 5: Launch the Flutter HMI (Runner Dashboard)**
```bash
cd ~/ros2_ws/src/addc/addc_hmi
flutter run -d web-server
```

**Terminal 6: View the Drone's Live Camera Feed**
```bash
source ~/ros2_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view
```
*(Select the base `/camera` topic from the dropdown, NOT the compressed one).*

---

## 5. Physical Flight Bringup (Raspberry Pi + Pixhawk)

### Step 1: Pre-Flight Safety Checklist (Ground Station & Hardware)
1. Ensure the Arducam IMX296 lens is clean and focused.
2. Power on the Pixhawk outdoors and wait for a solid 3D GPS lock (green flashing/solid LED).
3. Ensure the Safety Pilot's RC transmitter is powered on, bound, and Flight Mode on **CH5** is verified (Pos 1: POSHOLD/LOITER, Pos 2: GUIDED, Pos 3: RTL).
4. Place the drone directly over the takeoff/landing pad facing forward.

### Step 2: On the Ground Control Station (Laptop Running Mission Planner)
**Keep Mission Planner connected to your telemetry radio at all times! Do NOT disconnect!**

#### Method A: Instant .waypoints File Export (Recommended - No COM Port Conflicts!)
1. Run the grid generator tool on your laptop:
   ```bash
   python search_area_setup.py
   ```
2. Click **Load Mission Planner .poly Boundary File** and select your arena polygon.
3. Verify Search Altitude is set to `3.0m` (or competition requirement).
4. Click the blue button: **"Save as .waypoints File (Load in Mission Planner)"** and save as `addc_mission.waypoints`.
5. In Mission Planner (already connected to the drone):
   * Switch to the **Plan** (Flight Plan) tab at the top.
   * On the right-side panel, click **Load File** and select `addc_mission.waypoints`.
   * You will see the entire boustrophedon search grid plotted on the satellite map.
   * Click **Write** (or **Write WPs**) on the right-side panel.
   * *Done in 3 seconds! Mission is beamed directly into Pixhawk RAM without closing Mission Planner!*

#### Method B: Native Mission Planner Survey Grid (Zero Python Scripts)
1. In Mission Planner **Plan** screen, draw or load your arena polygon.
2. Right-click inside the polygon $\to$ select **Auto WP** $\to$ **Survey (Grid)**.
3. In the Survey dialog, set:
   * **Altitude:** `3.0m`
   * **Lane Spacing / Footprint:** `2.0m` (or based on camera FOV)
4. Click **Accept**, then click **Write** on the right side.
*(When the drone launches, `search_node` automatically pulls this mission from the Pixhawk!)*

### Step 3: Standalone Search Test (Optional In-Air Verification)
If you want to test **only** the autonomous search grid in the sky without vision or precision landing:
```bash
# Terminal 1: Start MAVROS
ros2 launch mavros apm.launch fcu_url:=/dev/ttyAMA0:921600

# Terminal 2: Start Search Planner
ros2 run addc_autonomy search_node --ros-args -p use_sim_time:=false -p search_altitude:=3.0

# Terminal 3: Start Mission Orchestrator (bypasses vision for search-only test)
ros2 run addc_autonomy mission_control --ros-args -p use_sim_time:=false -p search_altitude:=3.0 -p require_vision:=false
```

### Step 4: Full Competition Mission Launch (Entire Pipeline)
When ready for the full autonomous competition run (Takeoff $\to$ Search $\to$ QR Decode $\to$ HMI Sync $\to$ Return to Home $\to$ Precision Landing):

```bash
# High-Performance Competition Launch (Mutes high-frequency ROS 2 logs, leaves critical phases on)
source ~/ros2_ws/install/setup.bash
ros2 launch addc_autonomy flight_bringup.launch.py search_altitude:=3.0 enable_gui:=false competition_mode:=true

# Standard Testing Launch (Shows full verbose logs for debugging)
ros2 launch addc_autonomy flight_bringup.launch.py search_altitude:=3.0 enable_gui:=false competition_mode:=false
```
*(The physical launch file automatically enables the Fault-Tolerant Watchdog heartbeat, dynamically pulls waypoints, and uses PyZBar via the Picamera2 module).*

---

## 6. MAVROS Communication Diagnostic Commands

Check if Pixhawk and telemetry links are communicating properly:
```bash
# Check active ROS 2 topics
ros2 topic list

# Echo current drone flight state (Armed, GUIDED mode, etc.)
ros2 topic echo /mavros/state

# Echo current drone local coordinates (X, Y, Z altitude)
ros2 topic echo /mavros/local_position/pose

# Echo visual target offset errors from camera
ros2 topic echo /addc/vision/target_offset

# Echo decoded access digits
ros2 topic echo /addc/vision/decoded_digits
```

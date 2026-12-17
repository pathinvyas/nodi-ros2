# Nodi: learn ROS 2 by playing

A game-like ROS 2 course that runs entirely in the browser, in a single web page. It has animated lessons, quick practice rounds, a 2D Robot Lab with a working `ros2` terminal and Python nodes, and **SnoBots Robots**: 3D physics simulators of four real robots.

**Try it:** https://pathinvyas.github.io/nodi-ros2/

| | |
|---|---|
| ![The learning path](docs/screenshots/learn.jpg) | ![An animated lesson scene](docs/screenshots/lesson.jpg) |

## What's inside

| | |
|---|---|
| **Learn** | 12 units, 26 lessons and 153 exercises on ROS 2 Jazzy: the command line, publishers and subscribers, services, custom interfaces, parameters, launch files and TF2, in Python and C++, ending with a driver node for a microcontroller. Lessons are short animated scenes followed by a mix of exercise types (multiple choice, fill in the code, spot the bug, order the steps, drive the turtle). |
| **Robot Lab** | A 2D robot with a live ROS 2 graph. Use `ros2 topic echo`, `ros2 param set` and friends in the terminal, or write Python nodes with an rclpy-style API. Python runs in your browser through Pyodide. |
| **SnoBots Robots** | Physics simulators of a Hiwonder AiNex (24-joint small humanoid), a Unitree R1 (humanoid), an AgileX LIMO (four wheel modes) and a LIMO Cobot (LIMO with a 6-axis arm), plus **two LIMOs** sharing one world and one ROS graph, for namespaces, TF prefixes and remapping. Each has missions, a terminal, a Python code tab and a live topic graph, plus **broken-robot missions** (tickets where the robot starts with a fault that you fix with `ros2` commands) and a **Vision lab** (a simulated camera, with depth on R1 and on the gripper of the Cobot, and OpenCV in Python). |
| **Library** | Books and guides to read inside the app. It has a PDF reader with search (every match highlighted on the page, plus a results list), a contents panel, zoom, selectable text and a saved place in every book. Readers can also open their own PDFs, which stay in their browser. |
| **Practice, Notebook, Profile** | Review rounds, unit notes, XP, streaks and badges. Progress is saved in the browser. |

![AiNex walking with contact forces and centre of mass shown](docs/screenshots/ainex-physics.jpg)

![AiNex standing up by itself after a fall onto its back: it pushes up on its arms, swings its feet under, and rises](docs/screenshots/ainex-getup.jpg)

![Unitree R1 standing up by itself after a fall onto its front: it pushes up, brings its knees under, tucks its toes, sits back onto its feet and rises](docs/screenshots/r1-getup.jpg)

| | |
|---|---|
| ![Unitree R1 in the Isaac-style scene](docs/screenshots/r1-isaac.jpg) | ![LIMO Cobot holding a cube](docs/screenshots/cobot-pick.jpg) |
| ![LIMO driving to a navigation goal](docs/screenshots/limo-nav.jpg) | ![The Robot Lab](docs/screenshots/robot-lab.jpg) |

## The physics

The simulators run on a small rigid-body engine written for this project, in the spirit of MuJoCo (it is not MuJoCo itself):

- **Articulated dynamics.** Featherstone's recursive Newton–Euler algorithm gives the bias forces and the composite-rigid-body algorithm gives the mass matrix. Every link has mass and inertia.
- **Motors.** Joints are driven by implicit PD servos with torque and speed limits, rotor armature, damping and friction, so a robot can sag, stall or fall.
- **Contacts.** Boxes, spheres, capsules and wheels touch through soft contacts with Coulomb friction and rolling resistance. They are solved with warm-started projected Gauss–Seidel. Mecanum rollers use anisotropic friction. Two robots' chassis push apart along the axis of least overlap (a separating-axis test), so two LIMOs can bump into each other.
- **Walking.** The humanoids use a model-based controller: a footstep planner, a linear-inverted-pendulum / DCM centre-of-mass plan, capture-point stepping to catch pushes, and leg inverse kinematics. When a foot hits something solid (a pitch board or a goal post), AiNex stops and steps back instead of tripping (`bump_reflex`). R1 plans each step from where the last foot was aimed, so it walks at the speed it is told, and its commanded body leans against any measured tilt, which keeps the torso steady and lets it run at full speed and turn without tipping over backwards.
- **Getting up.** After a fall AiNex and R1 stand up by themselves, through the same physics. AiNex, from its back, pushes up on its arms, swings its feet under and rises like a squat in reverse, keeping its centre of mass over its feet; from its front it first rolls forward onto its back. R1, from its back, sits up with straight legs, pulls its feet in and rocks forward over them; from its front it pushes up, brings its knees under, tucks its toes and sits back onto its feet; lying on a side it first tips over. Its ankles bend less than AiNex's, so it rises from the deep squat leaning forward. The moves were found by an evolution-strategy search in this simulator, with the robot's own controller in the loop, and tested on falls in every direction (R1 also from damping mode). If something blocks AiNex three times, it waits for **Stand up** to be set on its feet by hand. R1 still hangs from a gantry in low-level mode, and the gantry sets it down once it hangs still.
- **Wheels and sensors.** LIMO's `/odom` is integrated from the wheel encoders, so it drifts when the tyres slip, and SLAM or navigation publish the `map → odom` correction. The IMU and odometry have noise.
- **Tools you'd expect from a physics sim.** Pause and single-step, slow motion, Ctrl+drag to push a robot or an object, overlays for contact forces, centre of mass and collision shapes, domain randomization (friction, mass, payload, motor strength, sensor noise), and MuJoCo-, Isaac- and classic-style scenes.
- **Simulated time.** Python nodes in the simulators run on the simulator's clock (`use_sim_time` is true), and message stamps carry simulated seconds, so pausing the sim pauses your timers too.

Honest limits: the real Unitree R1 walks with a learned (reinforcement-learning) policy and has its own stand-up motions, not this controller's, and the topic names are simplified for teaching. Always follow the vendor documentation before running code on real hardware.

## Broken-robot missions

LIMO, AiNex, R1 and the LIMO Cobot each have a **Fix it** tab with seven tickets, and the two-LIMO world has three more (see [Two robots, one graph](#two-robots-one-graph)). Each one restarts the robot with a real fault in its ROS graph and a bug report from a teammate. There is no button that fixes it: you find the cause and fix it in the terminal, as you would on a real robot.

![A Fix it ticket: SLAM gets no scans because of a QoS mismatch](docs/screenshots/limo-fix-it.jpg)

| Ticket | The fault | What you practise |
|---|---|---|
| The map won't grow | the lidar driver crashed at start-up | `ros2 node list`, `ros2 topic info`, `ros2 run` |
| LIMO is crawling | `max_linear_speed` left at 0.08 m/s | `ros2 param get/set`, double vs integer |
| LIMO ignores the joystick | the base still has a remap from a two-robot demo | `ros2 node info`, remapping, `topic_tools relay` |
| Echo works, SLAM doesn't | the lidar publishes best effort, SLAM wants reliable | `ros2 topic info --verbose`, QoS overrides |
| Where is the lidar? | nothing publishes `base_link → laser_link` | `tf2_echo`, `/tf_static`, `static_transform_publisher` |
| Two names for one lidar | scans say `frame_id: laser`, the tree says `laser_link` | `header.frame_id`, read-only parameters |
| Same topic, different language | the joystick sends `TwistStamped`, the base wants `Twist` | `ros2 topic list -t`, message types |

AiNex's tickets are about its head camera, its vision nodes and its walking controller. Its bringup starts `robot_state_publisher`, the walking controller, the `usb_cam` driver, a colour detector and a ball locator (which turns the ball's pixel into a point on the floor through TF).

| Ticket | The fault | What you practise |
|---|---|---|
| AiNex is blind | the camera driver crashed at start-up (`/dev/video0` was not there yet) | `ros2 node list`, `ros2 topic info`, `ros2 run` |
| Head tracking ignores the red block | the detector's `min_area` was raised far too high | `ros2 topic echo`, `ros2 param get/set` |
| AiNex trips over its own feet | `step_height` lowered to 6 mm, so the swinging foot scuffs the floor | gait parameters, `ros2 param dump` |
| Pictures, but nobody looks | the camera still has remaps from a two-robot demo | `ros2 node info`, remapping, `topic_tools relay` |
| Echo sees pictures, the detector does not | the camera publishes best effort, the detector wants reliable | `ros2 topic info --verbose`, QoS overrides |
| Where is the ball? | images stamped `frame_id: camera`, a frame the tree doesn't have | `header.frame_id`, optical frames, `static_transform_publisher` |
| AiNex won't walk from the joystick | the joystick sends `TwistStamped`, the controller wants `Twist` | `ros2 topic list -t`, message types |

R1's tickets are about its state machine, its RGB-D head camera and its follow-me demo. Its bringup starts `robot_state_publisher`, the motion controller bridge, the head camera driver and a person locator, which finds the visitor in the colour image, reads their depth and places them in `base_link` through TF. Follow me looks at the visitor and walks to about a metre from them.

| Ticket | The fault | What you practise |
|---|---|---|
| R1 doesn't see anyone | the camera driver crashed at start-up (no stereo camera on USB yet) | `ros2 node list`, `ros2 topic info`, `ros2 run` |
| R1 ignores the joystick | R1 is still in low-level mode from a PD lab, so the controller ignores `/cmd_vel` | `/loco/state`, `ros2 service call`, the robot's state machine |
| Head yes, feet no | follow me still has a remap from a two-robot demo, so its steps go to `/r1_b/cmd_vel` | `ros2 node info`, remapping, `topic_tools relay` |
| R1 looks away from people | the head controller's gain has the wrong sign | `ros2 param get/set`, control loops |
| Depth at 15 Hz, but nobody is found | depth is published best effort, the person locator wants reliable | `ros2 topic info --verbose`, QoS overrides |
| The visitor is a kilometre away | `depth_scale` 1.0 reads millimetres as metres | depth encodings (`16UC1`, `32FC1`), units |
| A frame went missing | an old robot description without `camera_optical_frame` | optical frames, `static_transform_publisher` with a rotation |

The Cobot's tickets are about its arm and the camera on its gripper. Its bringup adds three nodes to LIMO's: the arm driver, a `usb_cam` driver for the gripper camera and a cube detector, which places each cube it sees in `arm_base` from its width in pixels. The pick & place demo parks at the table, looks down, takes the cube's position from the detector and picks it up.

| Ticket | The fault | What you practise |
|---|---|---|
| The arm won't move | the arm driver crashed at start-up (the arm was switched off, so there was no `/dev/ttyACM0`) | `ros2 node list`, `ros2 topic info`, `ros2 run` |
| The arm is floppy | the servos were released for drag teaching and never powered again | the driver's log, `ros2 service call` with `std_srvs/SetBool` |
| Butterfingers | a reversed-gripper setting left over from the old gripper, so "open" closes it | hardware parameters, testing a part on its own |
| Where did red go? | the camera's white balance is fixed at 2800 K, so the picture is blue and red looks purple | the Vision tab's HSV readout, read-only camera parameters, `--ros-args -p` |
| The arm vanished from TF | the arm's joint states are remapped to `/arm/joint_states`, so `robot_state_publisher` never hears them | `tf2_echo`, `/joint_states`, `topic_tools relay` |
| Out of reach? | the driver reads goals in `base_link`, but the demo sends them in `arm_base` | coordinate frames, `tf2_echo`, IK limits |
| Two metres under the table | the detector assumes 30 cm foam cubes, so every distance is ten times too long | distance from a known size, units |

This works because the simulated graph follows the same rules as ROS 2: the robot's own nodes are processes you can stop and start again with `--ros-args -r … -p …`, a parameter of the wrong type crashes a node, publishers and subscriptions with incompatible QoS never connect (and warn once, like DDS discovery), latched `/tf_static` keeps each publisher's transforms, and the TF tree only contains frames that someone is actually publishing. A ticket checks the live simulation, so any fix that really works counts. Hints cost XP.

## Two robots, one graph

![robot2 following robot1 along the road, with robot2's camera in the corner, and the terminal logged in to robot2](docs/screenshots/fleet.jpg)

The **Two LIMOs** simulator puts two full LIMOs in the city arena, on one ROS graph. Each robot's launch file pushes its namespace onto every node (`/robot1/limo_base`, `/robot2/cmd_vel`) and puts the same name in front of every frame it publishes (`robot1/base_link`), the way multi-robot setups do it. The launch file is on the Info tab.

- **A laptop and two robots.** The terminal runs on a laptop on the robots' network, so it sees every topic, but the drivers are only installed on the robots: `ssh robot1` opens a shell there, and `exit` comes back. A node started by hand gets no namespace and none of the launch file's parameters unless you pass them (`--ros-args -r __ns:=/robot1 -p frame_id:=robot1/laser_link`), and `ros2 launch limo_bringup limo_start.launch.py namespace:=robot1` restarts a robot's whole bringup.
- **One TF tree.** Each robot runs amcl, which publishes `map → robotN/odom`, so `tf2_echo robot2/base_link robot1/base_link` chains through the map. Each odom frame starts where its robot was switched on. The 3D view and the map draw each scan where TF puts its `frame_id`, as RViz would.
- **They see and bump into each other.** A 2D lidar only sees the other LIMO's lidar head, a small arc in the scan, and the two chassis collide in the physics.
- **`tf2_ros` in Python.** The lab's rclpy has `tf2_ros` (`Buffer`, `TransformListener`, `TransformBroadcaster`, `StaticTransformBroadcaster`), fed by `/tf` and `/tf_static`, so a node can look up one robot in the other's frame. The Code tab's templates drive one robot through a namespaced node, follow the leader with TF, and watch both lidars from one node.

| Mission | What you do |
|---|---|
| Two of everything | `ros2 node list`: every LIMO node is there twice |
| One at a time | drive robot2 1 m while robot1 stays where it is |
| By name | drive robot1 50 cm with `ros2 topic pub` on `/robot1/cmd_vel` |
| Remap the keyboard | drive robot2 with `teleop_twist_keyboard --ros-args -r __ns:=/robot2` |
| Robot to robot | `ros2 run tf2_ros tf2_echo robot2/base_link robot1/base_link` |
| Tune one robot | `ros2 param set /robot2/limo_base max_linear_speed 0.3`, leaving robot1 alone |
| On board | `ssh robot1` and restart its lidar driver by hand, in its namespace and with its frame |
| Follow the leader | a Python node keeps robot2 0.3–1 m behind robot1, using TF, while you drive robot1 |

Its three Fix it tickets are about robot2:

| Ticket | The fault | What you practise |
|---|---|---|
| robot2 answers to the wrong name | robot2's base driver escaped its namespace and listens on the plain `/cmd_vel` | `ros2 node list`, `ssh`, relaunching with `namespace:=` |
| robot2 lost its body | robot2's `robot_state_publisher` runs without its `frame_prefix` | `/tf_static`, `tf2_echo`, read-only parameters |
| robot2 sees with robot1's eyes | robot2's lidar stamps its scans `robot1/laser_link`, copied from robot1's settings | `header.frame_id`, frames across robots |

## The Vision lab

All four robots have a camera, published the way a ROS 2 camera driver publishes it, and the Python tab runs OpenCV. R1's camera also measures depth, and the Cobot has a second camera on its gripper. The **Vision** tab is a small image viewer: pick any `sensor_msgs/Image` topic, then click a pixel (or use the arrow keys) to read its BGR and OpenCV HSV values, which are the numbers `cv2.inRange` needs.

- **OpenCV in Python.** `import cv2` loads OpenCV 4.10 (with the `aruco` module) and NumPy into Pyodide. The first run downloads about 15 MB, and the browser caches it after that. `cv_bridge.CvBridge` converts images both ways (`rgb8`, `bgr8`, `mono8`, `16UC1`, `32FC1` and more), and `cv2.imshow` opens a small window over the 3D view (`cv2.waitKey` returns -1, as it does with no key pressed).
- **Lazy cameras.** A camera renders the 3D scene from its pose in the TF tree, stamped on the sim clock, but only while a node wants the pixels, so `ros2 topic hz` and `ros2 topic bw` start it like any other subscriber. All are ideal pinholes: `camera_info` has the real intrinsics `K` and no distortion.
- **Checked from the world.** Like the Fix it tickets, the missions check the true state of the world (where the robot, the ball or the cube really are), and only count when your node is in charge.

### LIMO

![The line follower's cv2.imshow windows over the 3D view, and the Vision tab reading a pixel on the yellow line](docs/screenshots/limo-vision.jpg)

The `/camera/camera` node publishes `/camera/color/image_raw` (320×240 `rgb8`, 10 Hz, a 56° vertical field of view) and `/camera/color/camera_info`, in `camera_color_optical_frame`. `color_fps` and `enable_color` are parameters. Around the arena: the yellow centre line, five ArUco markers (`DICT_4X4_50`, 12 cm) on the walls and a kiosk, and a red and a magenta ball that roll when LIMO pushes them.

| Mission | What you do | Starter code |
|---|---|---|
| Camera check | measure the image rate with `ros2 topic hz` and read the intrinsics from `camera_info` | |
| Follow the yellow line | an HSV mask and image moments steer LIMO 4 m along the centre line | line follower |
| The magenta ball | change the colour tracker's thresholds so it stops 20–50 cm from the magenta ball | colour tracker |
| Marker reader | detect ArUco markers and publish four different IDs on `/marker_id` | marker reader |
| Dock at marker 7 | use `solvePnP` to park the camera 0.5 m in front of marker 7, square to it | marker reader |

### AiNex

![AiNex walking up to the ball with the ball walker's cv2.imshow window, and its head camera in the Vision tab](docs/screenshots/ainex-vision.jpg)

The head camera is a `usb_cam` driver: `/image_raw` (320×240 `rgb8`, 15 Hz) and `/camera_info`, in `camera_optical_frame`, through a 120° (diagonal) wide-angle lens. Your node aims it with `head_pan` and `head_tilt` on `/joint_commands`. On the pitch: the orange ball, three coloured blocks, and ArUco tags (`DICT_4X4_50`, 15 cm) on posts, plus a 20 cm tag 0 above the goal. Look down too far and the camera sees AiNex's own orange chest, which a careless colour filter will chase.

| Mission | What you do | Starter code |
|---|---|---|
| Camera check | measure the image rate with `ros2 topic hz` and read the intrinsics from `camera_info` | |
| Watch the ball | turn the head to keep the orange ball in the middle of the picture while AiNex walks | ball tracker (head) |
| Walk to the ball | find the ball, turn to it and walk until it is 10–25 cm in front | walk to the ball |
| Tag reader | detect ArUco tags around the pitch and publish three different IDs on `/marker_id` | tag reader |
| Vision striker | line up with the goal and score from a kick your node asks for on `/action_group` | walk to the ball |

### R1

![R1 facing the visitor, the RGB-D viewer's colour and depth windows over the 3D view, and the depth image in the Vision tab with a pixel read in millimetres](docs/screenshots/r1-vision.jpg)

R1's binocular depth camera is simplified to one registered pair: `/head_camera/color/image_raw` (320×240 `rgb8`, 15 Hz, 90° wide) and `/head_camera/depth/image_raw` (`16UC1` in millimetres, aligned pixel for pixel with the colour image, 0 where there is no depth), each with its `camera_info`, in `camera_optical_frame`. Depth is rendered from the scene's geometry between 0.2 and 6 m, with noise that grows with the square of the distance, as it does with stereo. Click the depth image in the Vision tab to read a pixel in millimetres. Your node aims the head with `head_yaw_joint` and `head_pitch_joint` on `/joint_commands`. In front of R1 stands a visitor in a violet vest: the Control tab makes them stand still or stroll a loop, and they step back when R1 comes too close.

| Mission | What you do | Starter code |
|---|---|---|
| Camera check | measure the colour image rate with `ros2 topic hz` and read the depth `camera_info` | |
| How far away? | find the vest in colour, take the median depth under it and publish it on `/visitor_distance` | how far is the visitor? |
| Eyes on the visitor | turn the head to keep the strolling visitor in the middle of the picture | head tracker |
| Follow me | walk after the strolling visitor and stay 0.7 to 1.4 m away from them | follow the visitor |
| A point in 3D | turn the vest's pixel and depth into a point with `K` and publish it on `/visitor_point` | where is the visitor? (3D) |

### LIMO Cobot

![The Cobot centred over the red cube, with the cube viewer's cv2.imshow window over the 3D view and the gripper camera in the Vision tab with a pixel read in HSV](docs/screenshots/cobot-vision.jpg)

The camera on the gripper is a `usb_cam` driver, `/arm_camera`: `/arm_camera/image_raw` (320×240 `rgb8`, 15 Hz) and `/arm_camera/camera_info` (fx = fy = 200, no distortion), in `arm_camera_optical_frame`, 30 mm beside the gripper and looking along it. With the gripper pointing down, the top of the picture is the arm's +x and its right is the arm's −y. Park at a cube with the Drive tab's buttons and press **Look down** in the Arm tab to see it from above; your node moves the arm with `/arm/coords_goal` (millimetres, in `arm_base`). One camera has no depth, but the cubes are 30 mm wide, so distance comes from size: z = fx × width ÷ width in pixels. The robot's own cube detector does exactly this and publishes `snobots_msgs/CubeDetection` on `/cube_detections`. The starter code's colour ranges were measured on the rendered picture, where a lit top looks paler than its paint, and they leave out the rest of the view from above: LIMO's dark-blue deck, its cyan lights and the lidar's orange ring.

| Mission | What you do | Starter code |
|---|---|---|
| Camera check | measure the gripper camera's rate with `ros2 topic hz` and read its `camera_info` | |
| Which colours? | name the cube colours in the picture on `/cubes_seen`, right 10 times | which colours? |
| Centre it | move the arm until the red cube sits in the middle of the picture for 2 s (image-based visual servoing) | centre the red cube |
| How far down? | place the red cube's top face from its width in pixels, and publish it on `/cube_point` in the camera's frame | how far down is it? |
| Pick by sight | find the red cube, centre it, move the gripper over it and pick it up, with the camera alone | pick by sight |

## The Library

The Library shelf is defined in `src/library.js`. A book can be in one of two forms:

- **Shipped with the app.** The PDF lives in `library/` and is published with the site. Only add PDFs you have the right to share publicly, for example your own guides or openly licensed books.
- **Bring your own copy** (`own: true`). This is for copyrighted books. The shelf shows the title and a link to the publisher, and each reader adds their own PDF from their device. It's kept in that browser's storage (IndexedDB) and never uploaded.

To add a shipped book:

1. Copy the PDF into `library/`.
2. Add an entry to `LIBRARY` in `src/library.js`.
3. Optionally, add a cover image in `library/covers/` and refer to it as `'LIBCOVER:<file>'`.

The build inlines covers and copies the PDFs next to `index.html`. `npm test` checks that every listed file exists and is a PDF.

To add a bring-your-own-copy book, add an entry with `own: true`, the publisher (`pub`), a `link` to the publisher's page and a cover `color`. The shelf draws its cover from those. Don't put the book's PDF anywhere in the repository; `npm test` fails if such an entry names a file.

The reader uses [PDF.js](https://mozilla.github.io/pdf.js/), loaded from a CDN when you first open a book.

## Run it locally

You need Python 3 to build. The page loads three.js and Pyodide from public CDNs, so the 3D view and Python need an internet connection.

```bash
python3 build.py                        # inlines src/ into dist/index.html
python3 -m http.server -d dist 8000     # then open http://localhost:8000
```

## Tests

The tests run the real simulator code in Node.js (version 18 or newer), without a browser:

```bash
npm test
```

- `tests/content.test.js` checks the course data: every lesson scene and every exercise answer key.
- `tests/physics.test.js` checks the engine against textbook answers: resting contact, Coulomb sliding distance, rolling without slipping, free fall of an articulated body, pendulum period.
- `tests/library.test.js` checks the Library list: shipped books are real PDFs with their covers, and bring-your-own-copy books ship no file.
- `tests/fix.test.js` opens every broken-robot ticket, checks that its fault is really there, and applies the fixes a ROS developer would try (restarting a node, `param set`, a relay, a static transform). It also checks the QoS, message-type and latching rules the tickets rely on, and that near misses (a transform 9 cm off, driving with `topic pub`) don't count.
- `tests/vision.test.js` checks LIMO's camera and vision missions: `camera_info` matches the field of view, the optical frame points z forward, images are only rendered while someone subscribes, the ArUco codes match OpenCV's, the pixel picker's HSV matches `cv2.cvtColor`, the starter thresholds catch the right colours, and each mission counts only when your node does the job.
- `tests/ainex_lab.test.js` checks AiNex as a ROS graph: its bringup, a TF tree that only holds published frames, and a camera that renders only for real subscribers while still feeding the robot's own vision nodes. It opens all seven AiNex tickets and fixes each one the usual ways (including the wrong bridge that a ticket must catch), and checks the five vision missions, the starter colour thresholds and the tag codes.
- `tests/r1_lab.test.js` does the same for R1: its bringup, the optical frame, colour and depth `camera_info`, a depth image rendered only for real subscribers, the person locator and follow me, the strolling visitor, all seven R1 tickets with their usual fixes (and a bridge without the optical rotation that must be caught), and the five vision missions with the starter vest thresholds.
- `tests/cobot_lab.test.js` does the same for the LIMO Cobot: its bringup, arm frames that exist only while its joint states reach `robot_state_publisher`, a gripper camera that renders only for real subscribers, the cube detector's accuracy, released servos, the demo picking by sight, all seven Cobot tickets with their usual fixes, and the five vision missions (one with odometry drift) with starter colour ranges checked against the rendered picture.
- `tests/fleet.test.js` checks the two-LIMO world: both bringups in their namespaces with prefixed frames joined at `map`, commands that reach one robot only, lidars that see each other's heads, collisions between the robots, the laptop and `ssh`, nodes started by hand without the launch file's settings, duplicate node names, relaunching a bringup, navigation for one robot, all eight missions, the three tickets with their fixes, and the Python `tf2_ros` against the simulator's own TF (it runs `python3` when it is installed).
- `tests/robots.test.js` drives the four robots:
  - AiNex stands, walks, turns, kicks and catches a push; after a hard one it stands back up by itself from its back and from its front, waits for `/stand_up` when `auto_stand_up` is off, and stops and steps back at the pitch boards instead of tripping
  - R1 walks at the speed it is told (forwards, backwards, sideways), runs at full speed and turns without falling, stands up by itself after falls in 12 directions (standing, walking or running), from its front, from either side and from damping mode, waits for `/loco/stand_up` when `auto_stand_up` is off, holds a joint in low-level PD mode, and is set down standing by the gantry even after a long, swinging hang
  - LIMO drives in all four wheel modes, with odometry that slips against a wall
  - LIMO navigates to a goal
  - the Cobot picks and sorts all three cubes

## Project layout

```
build.py            one-file build: src/ -> dist/index.html
src/
  core.js           app state, storage, UI helpers, icons
  anim.js           lesson animations
  content1.js       course content: units, lessons, exercises, notes
  content2.js
  lesson.js         lesson player and exercise types
  lab.js            Robot Lab: 2D robot, ROS 2 graph, terminal, Python runner
  pyworker.js       Pyodide web worker
  pyshim.py         rclpy-style API (with tf2_ros and cv_bridge) for the browser
  sno_kin.js        kinematic trees, forward and inverse kinematics
  sno_phys.js       the rigid-body physics engine
  sno_walk.js       biped walking controller (LIPM / DCM)
  sno_core.js       SnoBots 3D view, panels, physics tools
  sno_humanoid.js   humanoid models and simulator
  sno_robots.js     AiNex and R1: bringup, cameras, vision nodes, the visitor and missions
  sno_car.js        LIMO and LIMO Cobot: bringup, the arm driver, the gripper camera, the cube detector and the demo
  sno_fleet.js      two LIMOs in one world: namespaced robots, TF across robots, the laptop terminal and ssh
  sno_defs.js       robot definitions, missions, code templates
  sno_fix.js        broken-robot missions (Fix it tickets)
  sno_vision.js     Vision tab: image viewer, pixel picker, cv2.imshow windows
  library.js        Library shelf and PDF reader
  app.js            pages and routing
  styles.css        app styles
  sno.css           SnoBots styles
  library.css       Library and reader styles
library/            PDFs published with the app, and their covers
tests/              Node tests (see above)
docs/screenshots/   images for this README
```

## Notes

- The **Ask Nodi** tutor and cloud-synced progress use features of the Claude artifact viewer. Hosted anywhere else, such as GitHub Pages, the tutor is hidden and progress stays in the browser.
- The SnoBots simulators are unofficial educational simulators, made for learning. They are not affiliated with or endorsed by Hiwonder, Unitree, AgileX or Elephant Robotics. Robot names belong to their owners. Models are simplified and behaviour is approximate.
- Third-party code loaded at runtime: [three.js](https://threejs.org) (MIT), [Pyodide](https://pyodide.org) (MPL-2.0), [PDF.js](https://mozilla.github.io/pdf.js/) (Apache-2.0), and fonts from Google Fonts (SIL Open Font License). When a Python node imports them, [OpenCV](https://opencv.org) (Apache-2.0) and [NumPy](https://numpy.org) (BSD-3-Clause) come from Pyodide's package repository.
- *Patty's Guide to GitHub* in `library/` is by Pathin and is published with the app.
- The textbooks on the shelf (*Introduction to Autonomous Mobile Robots*, *Robot Modeling and Control* and *A Concise Introduction to Robot Programming with ROS2*) are copyrighted by their authors and publishers. Nodi doesn't include them. It lists each one with a link to its publisher, and readers add their own copies.

## License

MIT. See [LICENSE](LICENSE).

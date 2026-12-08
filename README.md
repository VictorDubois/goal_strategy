# Goal strategy of the Krabi robot

Chooses what to do: where and how to move (sends strat_movement to MainStrat), and what to do with the actuators (actuators2025). For that, it uses a strategy engine, based on Dijkstra

# Overview of the strategy engine

The robot is allowed to move only on the edges of a graph, that is constructed by hand. The vertices ("sommets") of the graph are called "etapes". They represent either:
- a place where the robot can perform an action (ex: grab the caisses from a ZoneDeRamassage in 2026)
- or simply a "point de passage", where the robot has nothing to do in particular

The graph is fine-tuned, so that the robot does not collide with the static obstacles, and can efficiently move from one interresting place to another.

When the robot needs a new goal (start of the match, when the previous is done, or in case the previous is unreachable), the following happens:
- the  [Dijkstra's algorithm](https://fr.wikipedia.org/wiki/Algorithme_de_Dijkstra#Distance_entre_la_ville_A_et_la_ville_J) is ran on the current graph, from where the robot currently is
- that gives the robot the distances to go to all the etapes
- an simple heuristic uses that + the potential points awarded by the various etapes, to choose the next goal
- using the state of the etapes after running dijkstra, that gives the shortest path to follow

Notes:
- "but A* is faster than Dijkstra!" => No and I don't care :p
  - No, because A* only computes the path between two points, while the heuristic needs the distances to all the etapes
  - I don't care, because the graph is hand made, has only ~30 vertices, so the compute time is negligible (even when it was computed on a microcontroler)
- there are quite a lot of added functionnalities, such as handling situations were an etape is unreachable, having multiple etapes for one action (ex: the same caisses can be taken from several places), activating an etape only after completing another, etc.

**For the engine internals** (how `update()` / Dijkstra / the `EtapeType` flags work, plus a "add your first etape" walkthrough), see [docs/ENGINE.md](docs/ENGINE.md).

<img width="1301" height="805" alt="rosgraph_editor_goalstrat" src="https://github.com/user-attachments/assets/9aab83fc-d9cc-45fe-bbb5-e99c101bc6aa" />

# Recalage bordure (before the match)

Optional. Before the tirette is pulled, the robot can push its back against two walls of the table to correct its pose (`map -> odom`, through the `correct_pose` service of `map_odom_publisher`, in [main_strategy](https://github.com/VictorDubois/main-strategy)), then come back to its start pose. See `src/goal/recalage.cpp`.

- Request it with the service `start_recalage` (`std_srvs/srv/Trigger`, button "RECALAGE BORDURE" of krabi_gui). It is accepted in `WAIT_TIRETTE_IN` and `WAIT_TIRETTE` (before or after the init), and refused during the init, during the match, if one is running, or with `use_lidar_loc` (AMCL owns `map -> odom`)
- Sequence: blue = wall X_MIN then Y_MIN, yellow = Y_MIN then X_MAX; each time align, push until the robot stops moving, correct the pose, move 10 cm away from the wall. Then go back to the start pose (`start_pose.x/y/theta`, from `xRobotPos`/`yRobotPos`/`zRobotOrientation`)
- A correction bigger than 15 cm or 20 degrees is refused (wrong wall, robot badly placed)
- If the tirette is inserted then pulled meanwhile, the recalage stops and the match starts
- The result is in the logs and in the diagnostics ("Recalage bordure failed: ..."). The robot then holds its position until the tirette is pulled
- Contact = the odometry is still (less than 2 mm for 0.3 s, after at least 2 cm of travel; 5 s timeout). It relies on the dedicated odometric wheels of the robot, which stop with the chassis.
- In simulation the odometry is the one of the driven wheels (Gazebo DiffDrive), which keep slipping against the wall: it is never still. The launch file sets `recalage.slip_margin` (0.05 m, only when `use_sim_time` is true): the push also ends once the robot has travelled the distance to the wall plus the margin ("contact (travel bound ...)" in the log), and the correction removes the slip. Consequence: **in simulation a wall that is not there is not detected** (the robot "touches" the air after 5 cm of margin). On the real robot the margin is 0: no wall means "no contact with the wall".
- In simulation, use `hold_tirette:=True` (krabi_bringup) to have the time to call the service, then `pull_tirette`

The robot boots without the tirette: the match only starts once the tirette was seen inserted, then removed.

`State::INIT` (initialisation of the actuators, about 10 s) does not block `loop()`: it runs in its own thread, and `loop()` has its own callback group, so that the diagnostics (published by the `Updater` of `node_main.cpp`) keep being published, whatever `loop()` is doing: "Initialisation in progress", "Recalage bordure in progress", ... The diagnostics also report the `state` (key/value).

# Outputs

## strat_movement
Custom message, sent to [main_strategy](https://github.com/VictorDubois/main-strategy), to detail where and how the robot should move (type: krabi_msgs/msg/StratMovement)
- What the the goal's pose
- Should the robot go forward/backwards
- What is the absolute max speed
- What is the max speed when reaching the goal
- What should the mode be (rotation only, translatation only, recalage bordure... See full list in the message)
- Should the odometry be reset

## actuators2025
Custom message, sent to the [actuator board](https://github.com/VictorDubois/ActuatorBoardCode), via the [CAN broker](https://github.com/VictorDubois/krabi-can-broker) (type: [Actuators2025](https://github.com/VictorDubois/krabi-msgs/blob/48950764bd21f7d45e99eb80eac04f454b944c8c/msg/Actuators2025.msg))
Controls how the actuators should move (

## Debug
Those are not used by the robot, but helpful to be displayed in Rviz/FoxGlove

### goal_pose
Pose of the current goal (type: [PoseStamped](https://docs.ros2.org/foxy/api/geometry_msgs/msg/PoseStamped.html))

### debug_etapes
Visualization of the etapes (type: [MarkerArray](https://docs.ros.org/en/noetic/api/visualization_msgs/html/msg/MarkerArray.html))

- red lines: bidirectionnal edges of the graph on which the robot is allowed to move
- red lines (bigger): path the robot is taking to go to the next goal
- red arrows: unidirectionnal edges of the graph on which the robot is allowed to move
- black cubes: etapes disabled (either not allowed yet, or disabled because the robot has failed to reach it - usually because of an obstacle)
- other shapes : year-specific objectives (2026: yellow/blue = caisses de noisettes, white squares = gardes manger)

2026 (Winter is coming):

<img width="500" height="295" alt="image" src="https://github.com/user-attachments/assets/241cd9c7-f1fd-43be-b8cb-98a4e4b6732e" />

2025 (The show must go on):

<img width="500" height="350" alt="Capture d’écran du 2026-06-01 13-33-53" src="https://github.com/user-attachments/assets/1844b7b9-5be3-4495-9406-41f30b331fdc" />

2024 (Farming Mars):

<img width="500" height="350" alt="image" src="https://github.com/user-attachments/assets/6cce0cf6-6dbb-47ed-9c8c-f9fae3a13756" />

2015 (Robomovies):

<img width="500" height="328" alt="krabi_2015_graph" src="https://github.com/user-attachments/assets/12686546-18d8-43ee-8835-3ec320bc1aed" />


## is_blue
Team color, received from ROS2 params, forwarded as a topic (type: [Bool](https://docs.ros2.org/foxy/api/std_msgs/msg/Bool.html))

# Inputs

There are a lot of them, but nothing major

## Messages from the actuators

### stepper_info
State of the Stepper motor (custom type: [InfosStepper](https://github.com/VictorDubois/krabi-msgs/blob/feature/ROS2/msg/InfosStepper.msg))

### ax12_X_info
State of the AX12 Servomotor n°X (custom type: [AX12Info](https://github.com/VictorDubois/krabi-msgs/blob/feature/ROS2/msg/AX12Info.msg))

### digitalRead
State of the digital inputs of the Actuator board. Each bit is the state of one input (type: [Byte](https://docs.ros2.org/foxy/api/std_msgs/msg/Byte.html))

### vacuum
State of the vaccum in the suction cup circuit (type: [Float32](https://docs.ros2.org/foxy/api/std_msgs/msg/Float32.html))

## caisses_sides
2026-specific: how are caisses oriented, from [krabi_caisse_detector](https://github.com/VictorDubois/krabi_caisse_detector) (custom type: [CaissesSides](https://github.com/VictorDubois/krabi-msgs/blob/feature/ROS2/msg/CaissesSides.msg))

## dynamic_obstacles
From lidar_strategy, the dynamic obstacles (usually other robots), in case we want to take them into account (type: [PoseArray](https://docs.ros2.org/foxy/api/geometry_msgs/msg/PoseArray.html))

## Match state
### tirette
State of the tirette, that signals the start of the Match, read as a GPIO (type: [Bool](https://docs.ros2.org/foxy/api/std_msgs/msg/Bool.html))

### remaining_time
Time remaining until the robot has to stop. Note: it is not the actual end of the match, as the PAMIs can move after that. (type: [Duration](https://docs.ros2.org/foxy/api/builtin_interfaces/msg/Duration.html))

# Guide to the files structure
## goal
- main.cpp: the main file, hosts the GoalStrat class. Ideally, it should be split up (~1.6k lines)
- subscriptionCreator/publisherCreator: handle the creation of ROS2 publishers and subscribers (initially for compile time performance)
- coupe202X.cpp: describes the graph on which the robot moves. Uses the classes defined in the krabilib <= this changes every year
- actuators2025.cpp: handles sending the orders to the actuator PCB
- bilig.cpp/grabi.cpp: complexe actuators for specific years. Defines the sequences to perform the various actions (ex: flip the 2026 caisses for bilig)
- pump/servomotor/stepper.cpp: simple actuators

## krabilib
- angle, distance, pose, position.cpp: define values and the operators to manipulate them
- stragie/strategiev3.cpp, etape.cpp, djikstra.cpp, mediumLevelAction.cpp: graph engine, used by coupe202X.cpp
- stragie/gardeManger, zoneDeRamassage, etc: year-specific action to realize. Corresponds to a vertex in the graph

# What to do for a new year
A lot!

- Define the new actions (ex: krabilib/stragie/gardeManger.cpp)
- Define a new coupe202X.cpp file, with:
  - How to visualize the actions (debugEtapes)
  - A new graph, in the constructor:
    - The new etapes with actions (int my_first_etape = Etape::makeEtape)
    - How are they linked (Etape::get(my_first_etape)->addVoisin(my_second_etape))
  - Define the scoring (getScoreEtape)
- If needed, add a new actuator (ex: bilig)
- Modify main.cpp, with "#ifdef YEAR_202X" => adapt all the year-specific sections
- Go from there. Whenever you have something that compiles, you can start the goal_strategy (`krabi && ros2 launch goal_strategy goal_strat_launch.py`), and view the graph on rviz/foxglove

## 2027 template

The 2027 skeleton is compiled but not active (`YEAR_2026` is still defined in `goal.h`; replace it by `YEAR_2027` to switch).

- `krabilib/strategie`: `pierre.h` (`Pierre`), `carrierePierres` (`CARRIERE_PIERRES`), `constructionMur` (`EMPLACEMENT_MUR`, can host the porte), `constructionTour` (`EMPLACEMENT_TOUR`), `graal` (`GRAAL`, single pickup spot, carried on the robot's roof), `stockPierres.h` (`StockPierres` / `Actionneur`, `NOMBRE_ACTIONNEURS` to be decided: 2 or 3).
- `goal/coupe2027.cpp`: placeholder graph (coordinates are TODO) and scoring. An used spot becomes a waypoint (`Etape::finir()`); only the porte is tracked (`StockPierres::isPorteConstruite`).
- The robot must be back in its base before the PAMIs attack (`TEMPS_RETOUR_BASE_MS`, 85 s). The funny action (boulets) needs no etape.
- Still to do: real coordinates, actuators (`main.cpp` TODOs under `YEAR_2027`), 2027 tests, simulator world/map.

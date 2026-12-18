cmake_minimum_required(VERSION 3.5)
project(goal_strategy)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_definitions(-D STANDALONE_STRATEGIE)
add_definitions(-D USE_ROS)
add_definitions(-D USE_IOSTREAM)
#set(ROS_BUILD_TYPE Debug)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
#find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(krabi_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
#find_package(krabilib REQUIRED)
#find_package(tf_conversions REQUIRED)
#find_package(eigen_conversions REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

include_directories(include)

add_library(krabilib
  src/krabilib/angle.cpp  
  src/krabilib/distance.cpp  
  src/krabilib/position.cpp  
  src/krabilib/pose.cpp  
)

add_library(krabilib_strat
  src/krabilib/strategie/dijkstra.cpp   
  src/krabilib/strategie/strategiev3.cpp
  src/krabilib/strategie/etape.cpp      
  src/krabilib/strategie/mediumLevelAction.cpp
  src/krabilib/strategie/aireDeConstruction.cpp
  src/krabilib/strategie/stockDeMatierePremiere.cpp
  src/krabilib/strategie/thermometre.cpp
  src/krabilib/strategie/zoneDeRamassage.cpp
  src/krabilib/strategie/gardeManger.cpp
  src/krabilib/strategie/carrierePierres.cpp
  src/krabilib/strategie/constructionMur.cpp
  src/krabilib/strategie/constructionTour.cpp
  src/krabilib/strategie/graal.cpp
  src/krabilib/strategie/graphLoader.cpp
)
target_link_libraries(krabilib_strat yaml-cpp)

add_executable(goal_strategy_node
  src/goal/node_main.cpp
  src/goal/main.cpp
  src/goal/goal_logic.cpp
  src/goal/subscriptionCreator.cpp
  src/goal/publisherCreator.cpp
  #src/goal/AX12.cpp
  src/goal/coupe2025.cpp
  src/goal/coupe2026.cpp
  src/goal/coupe2027.cpp
  src/goal/pump.cpp
  src/goal/servomotor.cpp
  src/goal/grabi.cpp
  src/goal/stepper.cpp
  src/goal/actuators2025.cpp
  src/goal/billig.cpp
  src/goal/ventouseurCote.cpp
  src/goal/recalage.cpp
)

target_link_libraries(goal_strategy_node krabilib_strat krabilib )

ament_target_dependencies(goal_strategy_node 
  rclcpp
  ament_index_cpp
  geometry_msgs
  std_msgs 
  krabi_msgs
  visualization_msgs
  #eigen_conversions
  tf2_eigen#_conversions
  tf2_ros
  tf2_geometry_msgs
  diagnostic_updater
  std_srvs
  #tf_conversions
  #sensor_msgs
)

ament_target_dependencies(krabilib_strat 
  ament_index_cpp
  rclcpp 
  tf2_eigen
  tf2_ros
  tf2_geometry_msgs
)


ament_target_dependencies(krabilib 
  ament_index_cpp
  rclcpp 
  tf2_eigen
  tf2_ros
  tf2_geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # --- Tier 1: evergreen unit tests (pure logic + geometry, no competition rules) ---
  # These assert only year-agnostic invariants and must keep passing across years.
  ament_add_gtest(test_goal_logic
    test/test_goal_logic.cpp
    src/goal/goal_logic.cpp
  )
  target_include_directories(test_goal_logic PRIVATE include)
  target_link_libraries(test_goal_logic krabilib_strat krabilib)
  ament_target_dependencies(test_goal_logic ament_index_cpp
    rclcpp geometry_msgs tf2_eigen tf2_ros tf2_geometry_msgs diagnostic_updater std_srvs)

  ament_add_gtest(test_geometry
    test/test_geometry.cpp
  )
  target_include_directories(test_geometry PRIVATE include)
  target_link_libraries(test_geometry krabilib)
  ament_target_dependencies(test_geometry ament_index_cpp
    rclcpp geometry_msgs tf2_eigen tf2_ros tf2_geometry_msgs diagnostic_updater std_srvs)

  # --- Tier 2: seasonal characterization of THIS YEAR's graph ---
  # The test body is guarded by YEAR_2026 (from goal.h): when the year flips it
  # compiles to an empty main and is replaced by test_coupe2027.cpp.
  ament_add_gtest(test_coupe2026
    test/test_coupe2026.cpp
    src/goal/coupe2026.cpp
  )
  target_include_directories(test_coupe2026 PRIVATE include)
  target_link_libraries(test_coupe2026 krabilib_strat krabilib)
  ament_target_dependencies(test_coupe2026
    rclcpp ament_index_cpp geometry_msgs std_msgs krabi_msgs visualization_msgs
    tf2_eigen tf2_ros tf2_geometry_msgs diagnostic_updater std_srvs)

  # --- Integration tests for the mission-planning engine (StrategieV3 + Dijkstra + Etape) ---
  # Evergreen: drives a custom minimal graph, no competition data, no ROS node.
  ament_add_gtest(test_mission_graph
    test/test_mission_graph.cpp
  )
  target_include_directories(test_mission_graph PRIVATE include)
  target_link_libraries(test_mission_graph krabilib_strat krabilib)
  ament_target_dependencies(test_mission_graph ament_index_cpp
    rclcpp geometry_msgs tf2_eigen tf2_ros tf2_geometry_msgs diagnostic_updater std_srvs)

  # --- YAML graph loader: expressions, format, errors + golden dumps of the year graphs ---
  ament_add_gtest(test_graph_loader
    test/test_graph_loader.cpp
    src/goal/coupe2026.cpp
    src/goal/coupe2027.cpp
  )
  target_include_directories(test_graph_loader PRIVATE include)
  target_compile_definitions(test_graph_loader PRIVATE
    GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/golden"
    STRATEGIES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/strategies")
  target_link_libraries(test_graph_loader krabilib_strat krabilib)
  ament_target_dependencies(test_graph_loader
    rclcpp geometry_msgs std_msgs krabi_msgs visualization_msgs ament_index_cpp
    tf2_eigen tf2_ros tf2_geometry_msgs diagnostic_updater)

  # --- Basic ROS 2 node tests: construction + pub/sub/service wiring + tirette->RUN ---
  # Compiles the full node implementation EXCEPT node_main.cpp (avoids a second main()).
  set(GOAL_NODE_SOURCES
    src/goal/main.cpp
    src/goal/goal_logic.cpp
    src/goal/subscriptionCreator.cpp
    src/goal/publisherCreator.cpp
    src/goal/coupe2025.cpp
    src/goal/coupe2026.cpp
    src/goal/coupe2027.cpp
    src/goal/pump.cpp
    src/goal/servomotor.cpp
    src/goal/grabi.cpp
    src/goal/stepper.cpp
    src/goal/actuators2025.cpp
    src/goal/billig.cpp
    src/goal/ventouseurCote.cpp
    src/goal/recalage.cpp
  )
  ament_add_gtest(test_goal_strat_node
    test/test_goal_strat_node.cpp
    ${GOAL_NODE_SOURCES}
  )
  target_include_directories(test_goal_strat_node PRIVATE include)
  target_link_libraries(test_goal_strat_node krabilib_strat krabilib)
  ament_target_dependencies(test_goal_strat_node 
    rclcpp geometry_msgs std_msgs krabi_msgs visualization_msgs ament_index_cpp
    tf2_eigen tf2_ros tf2_geometry_msgs diagnostic_updater std_srvs)

  # --- The recalage bordure, from the service to the end of the sequence, with a fake robot ---
  ament_add_gtest(test_goal_recalage
    test/test_goal_recalage.cpp
    ${GOAL_NODE_SOURCES}
    TIMEOUT 180
  )
  target_include_directories(test_goal_recalage PRIVATE include test)
  target_link_libraries(test_goal_recalage krabilib_strat krabilib)
  ament_target_dependencies(test_goal_recalage ament_index_cpp
    rclcpp geometry_msgs std_msgs krabi_msgs visualization_msgs
    tf2_eigen tf2_ros tf2_geometry_msgs diagnostic_updater std_srvs)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

install(DIRECTORY launch strategies
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/krabilib
  DESTINATION include)

install(TARGETS
  goal_strategy_node
  DESTINATION lib/${PROJECT_NAME}/
)

install(
  TARGETS krabilib
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)



ament_package()
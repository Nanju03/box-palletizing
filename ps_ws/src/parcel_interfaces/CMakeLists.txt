cmake_minimum_required(VERSION 3.8)
project(parcel_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(unique_identifier_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/FeedParcel.action"
  "action/PickPlace.action"
  "msg/BottomScan.msg"
  "msg/CellState.msg"
  "msg/DestinationState.msg"
  "msg/DeviceState.msg"
  "msg/Fault.msg"
  "msg/FeedResult.msg"
  "msg/MotionPermit.msg"
  "msg/Observation.msg"
  "msg/OccupancySnapshot.msg"
  "msg/ParcelInfo.msg"
  "msg/PlacementResult.msg"
  "msg/PoseEvidence.msg"
  "msg/RequestKey.msg"
  "msg/SlotRef.msg"
  "msg/SlotState.msg"
  "srv/GetOperation.srv"
  "srv/GetState.srv"
  "srv/TurntableCommand.srv"
  "srv/MeasureBox.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs unique_identifier_msgs
)

install(PROGRAMS
  scripts/cell_coordinator
  scripts/mock_mio
  scripts/nero_feed
  scripts/turntable_serial
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES scripts/bench_tracker.py scripts/object_data.py scripts/inspection_flow.py
  DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()

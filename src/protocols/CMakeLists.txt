# Copyright (c) 2023, AgiBot Inc.
# All rights reserved.

set_namespace()

if(AIMRT_MUJOCO_SIM_BUILD_WITH_ROS2)
  add_subdirectory(joint_msgs)
  add_subdirectory(mujoco_sim_msgs)
endif()

# Preserve the official import paths in both the protobuf and AimRT RPC descriptors.
set(hand_protos
    aimdk/protocol/common/control_source.proto
    aimdk/protocol/common/header.proto
    aimdk/protocol/common/rpc.proto
    aimdk/protocol/common/timestamp.proto
    aimdk/protocol/hal/hand/agi_o10_hand.proto
    aimdk/protocol/hal/hand/hal_hand_service.proto
    aimdk/protocol/hal/hand/hand.proto
    aimdk/protocol/hal/hand/hand_channel.proto)
set(hand_generated)
foreach(proto IN LISTS hand_protos)
  string(REPLACE ".proto" ".pb.cc" source ${proto})
  string(REPLACE ".proto" ".pb.h" header ${proto})
  list(APPEND hand_generated ${CMAKE_CURRENT_BINARY_DIR}/${source} ${CMAKE_CURRENT_BINARY_DIR}/${header})
endforeach()
set(hand_rpc aimdk/protocol/hal/hand/hal_hand_service)
list(APPEND hand_generated ${CMAKE_CURRENT_BINARY_DIR}/${hand_rpc}.aimrt_rpc.pb.cc ${CMAKE_CURRENT_BINARY_DIR}/${hand_rpc}.aimrt_rpc.pb.h)
add_custom_command(
  OUTPUT ${hand_generated}
  COMMAND protobuf::protoc -I . --cpp_out=${CMAKE_CURRENT_BINARY_DIR} ${hand_protos}
  COMMAND protobuf::protoc -I . --aimrt_rpc_out=${CMAKE_CURRENT_BINARY_DIR} --plugin=protoc-gen-aimrt_rpc=$<TARGET_FILE:aimrt::tools::protoc_plugin_cpp_gen_aimrt_cpp_rpc>
          ${hand_rpc}.proto
  DEPENDS ${hand_protos} protobuf::protoc aimrt::tools::protoc_plugin_cpp_gen_aimrt_cpp_rpc
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  VERBATIM)
add_library(o10_protocol STATIC ${hand_generated})
target_include_directories(
  o10_protocol
  PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(
  o10_protocol
  PUBLIC protobuf::libprotobuf
         aimrt::interface::aimrt_module_protobuf_interface)

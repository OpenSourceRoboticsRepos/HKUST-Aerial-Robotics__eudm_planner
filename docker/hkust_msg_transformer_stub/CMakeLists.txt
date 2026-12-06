# Replication stub: the original hkust_msg_transformer package (HKUST internal) is not public.
# Only the message types referenced by eudm_planner's headers are reconstructed here,
# with the fields used in eudm_planner/inc/eudm_planner/eudm_utils.h.
cmake_minimum_required(VERSION 2.8.3)
project(hkust_msg_transformer)
find_package(catkin REQUIRED COMPONENTS message_generation std_msgs geometry_msgs)
add_message_files(FILES State.msg PlainTrajectory.msg PlainElement.msg PlainOutput.msg
                  Vins.msg MotSet.msg LaneSet.msg Freespace.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs geometry_msgs)

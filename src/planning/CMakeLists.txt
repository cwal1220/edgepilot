# 횡 플래너: 차선 변경 desire, 횡 MPC, 경로 선택.
add_edgepilot_library(planning
  desire_helper.cc
  lane_keeping_law.cc
  lane_line_filter.cc
  lane_split.cc
  lateral_mpc.cc
  lateral_planner.cc
  path_memory.cc
)
target_link_libraries(planning PUBLIC control_core common)

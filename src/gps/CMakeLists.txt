# GPS. 소스(지금은 아이폰 앱: 한 줄 JSON 풀이와 TCP 서버)는 호스트에서도 검사하고, 발행하는 gpsd는 보드에만.
add_edgepilot_library(gps phone_line.cc phone_link.cc)
target_link_libraries(gps PUBLIC utils_json common)

if(EDGEPILOT_BUILD_RUNTIME)
  # GPS 토픽(/edgepilot_gps_location)을 쓰는 단 하나의 프로세스. 앱은 TCP 8766으로 접속한다. 녹화 전용.
  add_executable(gpsd gpsd.cc)
  configure_board_target(gpsd common gps)
endif()

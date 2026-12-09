# GPS. NMEA 풀이(gps/nmea.h)는 호스트에서도 검사하고, UART를 읽어 발행하는 gpsd는 보드에만.
add_edgepilot_library(gps nmea.cc)
target_link_libraries(gps PUBLIC common)

if(EDGEPILOT_BUILD_RUNTIME)
  # GPS 토픽(/edgepilot_gps_location)을 쓰는 단 하나의 프로세스. UART2의 GPS 모듈을 읽고 시스템 시계를 맞춘다.
  add_executable(gpsd gpsd.cc)
  configure_board_target(gpsd common gps)
endif()

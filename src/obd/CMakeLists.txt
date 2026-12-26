# OBD-II 포트(블루투스 ELM327)로 차의 진단 서버를 쓰는 기능과 그 링크를 맡는 obdd. ELM327은 한 번에 한 연결만
# 받으므로 OBD 기능은 모두 obdd가 맡는다. 지금은 통합 게이트웨이로 방향지시등을 켜는 gateway_lamp(호스트에서도
# 빌드한다) 하나다.
add_edgepilot_library(obd gateway_lamp.cc)

if(EDGEPILOT_BUILD_RUNTIME)
  add_executable(obdd obdd.cc)
  configure_board_target(obdd common obd utils_json)
endif()

# camerad와, 웹 콘솔 BEV에 카메라를 JPEG로 보내는 streamd. 보드에서만 빌드한다.
if(EDGEPILOT_BUILD_RUNTIME)
  add_executable(camerad camerad.cc)
  configure_board_target(camerad common maixcam2_media)

  add_executable(streamd streamd.cc)
  configure_board_target(streamd common maixcam2_jpeg)
endif()

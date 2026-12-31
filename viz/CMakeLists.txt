# Viewer plugins (core · Qt · web · terminal) of the two arms. Each library is built only where its srf-viz target exists.
# After srf-viz, srf-manipulation and openarm-srf, from an app viewer:
#   add_subdirectory(<openarm-srf>/viz ${CMAKE_CURRENT_BINARY_DIR}/openarm_srf_viz)
#
# core/  — 화면 셋이 같이 쓰는 것 (openarm_srf::viz_core): 걸음 · 계획 · 멈추기 (ArmTeleop), 그것을 부르는 막대와 기본자세 (ArmMover), App 마다 관절 값 (ArmStates), 보여 줄 값 (ArmsModel: Qt · 터미널)
# qt/    — Qt 칸과 탭 (openarm_srf::viz_qt)   web/ — 웹 (openarm_srf::viz_web)   tui/ — 터미널 (openarm_srf::viz_tui)
if(TARGET srf_viz::core AND TARGET openarm_srf::arms AND NOT TARGET openarm_srf_viz_core)
  add_library(openarm_srf_viz_core STATIC core/arm_teleop.cpp core/arm_states.cpp core/planned_arm.cpp core/arm_mover.cpp core/arms_model.cpp core/joint_limits.cpp)
  add_library(openarm_srf::viz_core ALIAS openarm_srf_viz_core)
  target_include_directories(openarm_srf_viz_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(openarm_srf_viz_core PUBLIC openarm_srf::arms srf_viz::core)
  target_compile_options(openarm_srf_viz_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::qt AND TARGET openarm_srf_viz_core AND NOT TARGET openarm_srf_viz_qt)
  add_library(openarm_srf_viz_qt STATIC qt/openarm_srf_qt_plugin.cpp qt/arms_panel.cpp qt/joint_row.cpp qt/torque_button.cpp
    qt/arm_view/arm_view.cpp qt/arm_view/arm_scene.cpp qt/arm_view/arm_handle.cpp qt/arm_view/arm_ways.cpp qt/arm_view/plan_bar.cpp qt/arm_view/plan_player.cpp)
  add_library(openarm_srf::viz_qt ALIAS openarm_srf_viz_qt)
  target_link_libraries(openarm_srf_viz_qt PUBLIC openarm_srf::viz_core srf_viz::qt)
  target_compile_definitions(openarm_srf_viz_qt PUBLIC QT_NO_EMIT)  # Signal::emit (srf_viz/core/signal.hpp)
  target_compile_options(openarm_srf_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
  if(OPENARM_SRF_BUILD_TESTS)
    get_target_property(_openarm_srf_viz_dir srf_viz_core SOURCE_DIR)  # srf-viz 의 시험 틀 (tests/support)
    add_executable(openarm_srf_viz_qt_tests tests/test_arm_view_qt.cpp)
    target_include_directories(openarm_srf_viz_qt_tests PRIVATE ${_openarm_srf_viz_dir}/tests)
    target_link_libraries(openarm_srf_viz_qt_tests PRIVATE openarm_srf::viz_qt)
    target_compile_options(openarm_srf_viz_qt_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME openarm_srf_viz_qt_tests COMMAND openarm_srf_viz_qt_tests)
  endif()
endif()

if(TARGET srf_viz::web AND TARGET openarm_srf_viz_core AND NOT TARGET openarm_srf_viz_web)
  add_library(openarm_srf_viz_web STATIC web/openarm_srf_web_plugin.cpp web/arm_teleop_rpc.cpp web/arm_page.cpp)
  add_library(openarm_srf::viz_web ALIAS openarm_srf_viz_web)
  target_link_libraries(openarm_srf_viz_web PUBLIC openarm_srf::viz_core srf_viz::web)
  target_compile_definitions(openarm_srf_viz_web PRIVATE OPENARM_SRF_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/../artifacts/viz/web")
  target_compile_options(openarm_srf_viz_web PRIVATE -Wall -Wextra -Wpedantic)
  srf_viz_web_library(openarm_srf_viz_web)  # web/front/*.ts → ../artifacts/viz/web/openarm_srf.js
  find_program(NODE_EXECUTABLE node)  # 멈춘 뒤에 팔로 나가지 않는지, 진짜 Chrome 으로 (없으면 그렇다고 하고 지나간다)
  if(OPENARM_SRF_BUILD_TESTS AND NODE_EXECUTABLE)
    get_target_property(_openarm_srf_viz_web_dir srf_viz_web_core SOURCE_DIR)
    add_test(NAME openarm_srf_viz_web COMMAND ${NODE_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_web.mjs ${_openarm_srf_viz_web_dir})
  endif()
endif()

if(TARGET srf_viz::features_tui AND TARGET openarm_srf_viz_core AND NOT TARGET openarm_srf_viz_tui)
  add_library(openarm_srf_viz_tui STATIC tui/openarm_plugin.cpp tui/arms_page.cpp tui/arms_table.cpp)
  add_library(openarm_srf::viz_tui ALIAS openarm_srf_viz_tui)
  target_link_libraries(openarm_srf_viz_tui PUBLIC openarm_srf::viz_core srf_viz::features_tui)
  target_compile_options(openarm_srf_viz_tui PRIVATE -Wall -Wextra -Wpedantic)
endif()

srf_engine_translations(openarm_srf_viz_core openarm_srf_viz_qt openarm_srf_viz_web openarm_srf_viz_tui)  # ../artifacts/lang

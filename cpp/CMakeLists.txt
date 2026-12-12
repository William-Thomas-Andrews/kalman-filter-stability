file(GLOB KF_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/kf/*.cpp)

add_library(kf_core ${KF_SOURCES})

target_include_directories(kf_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_compile_options(kf_core PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>)

add_executable(kfstab apps/main.cpp)
target_link_libraries(kfstab PRIVATE kf_core)
set_target_properties(kfstab PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)

if(KF_BUILD_TESTS)
  add_executable(kf_tests tests/test_main.cpp)
  target_link_libraries(kf_tests PRIVATE kf_core)
  set_target_properties(kf_tests PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)
  add_test(NAME kf_tests COMMAND kf_tests)
endif()

target_include_directories(xr PUBLIC "${CMAKE_CURRENT_LIST_DIR}")
file(GLOB MODULE_SOURCES CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_LIST_DIR}/*.cpp"
     "${CMAKE_CURRENT_LIST_DIR}/*.cc"
     "${CMAKE_CURRENT_LIST_DIR}/*.cxx"
     "${CMAKE_CURRENT_LIST_DIR}/*.c")
target_sources(xr PRIVATE ${MODULE_SOURCES})

if(BUILD_TESTING)
  add_executable(encoder_test "${CMAKE_CURRENT_LIST_DIR}/tests/encoder_test.cpp")
  target_link_libraries(encoder_test PRIVATE xr)
  add_test(NAME encoder_test COMMAND encoder_test)
endif()

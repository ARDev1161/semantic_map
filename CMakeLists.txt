cmake_minimum_required(VERSION 3.16)
project(semantic_map VERSION 0.1.0 LANGUAGES CXX)
find_package(Threads REQUIRED)
add_library(semantic_map src/store.cpp)
target_compile_features(semantic_map PUBLIC cxx_std_17)
target_include_directories(semantic_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(semantic_map PUBLIC Threads::Threads)
include(CTest)
if(BUILD_TESTING)
  add_executable(semantic_map_test tests/test_store.cpp)
  target_link_libraries(semantic_map_test PRIVATE semantic_map)
  add_test(NAME passive_core COMMAND semantic_map_test)
  add_executable(semantic_map_validation_test tests/test_validation.cpp)
  target_link_libraries(semantic_map_validation_test PRIVATE semantic_map)
  add_test(NAME spatial_validation COMMAND semantic_map_validation_test)
  add_executable(semantic_map_batch_test tests/test_batch.cpp)
  target_link_libraries(semantic_map_batch_test PRIVATE semantic_map)
  add_test(NAME atomic_source_batch COMMAND semantic_map_batch_test)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS semantic_map EXPORT semantic_mapTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT semantic_mapTargets NAMESPACE semantic_map::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/semantic_map)
configure_package_config_file(cmake/semantic_mapConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/semantic_mapConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/semantic_map)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/semantic_mapConfigVersion.cmake
  VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/semantic_mapConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/semantic_mapConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/semantic_map)


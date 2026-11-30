set(BEPNP_RUNNER runSequence)
 
add_executable(${BEPNP_RUNNER} runSequence.cpp)
find_package(Threads REQUIRED)
target_link_libraries(${BEPNP_RUNNER} PRIVATE bepnp bepnp_warnings Threads::Threads)
 
if(TARGET bepnp_viewer)
  target_link_libraries(${BEPNP_RUNNER} PRIVATE bepnp_viewer)
  target_compile_definitions(${BEPNP_RUNNER} PRIVATE BEPNP_HAVE_VIEWER=1)
  message(STATUS "BEPnP: ${BEPNP_RUNNER} built WITH the live plot window")
else()
  message(WARNING "BEPnP: ${BEPNP_RUNNER} built WITHOUT the live plot window "
                  "(BEPNP_BUILD_VIEWER=${BEPNP_BUILD_VIEWER}; see the viewer "
                  "messages above)")
endif()
 
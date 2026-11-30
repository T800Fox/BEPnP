# Live performance viewer: Dear ImGui + ImPlot on GLFW / OpenGL 3.
# Built only when GLFW and OpenGL are installed
#   (Ubuntu: sudo apt install libglfw3-dev libgl-dev).
# ImGui and ImPlot are fetched at configure time; stb_image_write.h (public
# domain, PNG saving) is kept in third_party/.

find_package(OpenGL QUIET)
find_package(glfw3 3.3 QUIET)

if(NOT OpenGL_FOUND OR NOT glfw3_FOUND)
  message(WARNING
    "BEPnP viewer disabled: GLFW3 and/or OpenGL development files not found "
    "(sudo apt install libglfw3-dev libgl-dev). The demo will run headless.")
  return()
endif()

include(FetchContent)
# Shallow clones of the release tags only (a full ImGui clone is ~140 MB of
# history), with git's progress shown so the configure step does not look
# stuck on first run. Later configures reuse the build/_deps copies.
set(FETCHCONTENT_QUIET OFF)
message(STATUS "BEPnP viewer: fetching Dear ImGui v1.90.4 and ImPlot v0.16 (first configure only)")
FetchContent_Declare(imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.90.4
  GIT_SHALLOW TRUE
  GIT_PROGRESS TRUE)
FetchContent_Declare(implot
  GIT_REPOSITORY https://github.com/epezent/implot.git
  GIT_TAG v0.16
  GIT_SHALLOW TRUE
  GIT_PROGRESS TRUE)
FetchContent_MakeAvailable(imgui implot)
set(FETCHCONTENT_QUIET ON)

# Third-party sources: no project warning flags.
add_library(bepnp_imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/imgui_demo.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
  ${implot_SOURCE_DIR}/implot.cpp
  ${implot_SOURCE_DIR}/implot_items.cpp
  ${implot_SOURCE_DIR}/implot_demo.cpp)
target_include_directories(bepnp_imgui SYSTEM PUBLIC
  ${imgui_SOURCE_DIR}
  ${imgui_SOURCE_DIR}/backends
  ${implot_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
target_link_libraries(bepnp_imgui PUBLIC glfw OpenGL::GL)

add_library(bepnp_viewer STATIC src/live_viewer.cpp)
target_include_directories(bepnp_viewer PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(bepnp_viewer
  PUBLIC bepnp_imgui
  PRIVATE bepnp_warnings)

message(STATUS "BEPnP viewer enabled: GLFW ${glfw3_VERSION}, ImGui v1.90.4, ImPlot v0.16")

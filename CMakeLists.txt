cmake_minimum_required(VERSION 3.10)
project(trucksim C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT MSVC)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Wno-unused-parameter")
  set(CMAKE_C_FLAGS_RELEASE "-O2")
endif()

# --- Pflicht: SDL2 (Fenster/Eingabe/Ausgabe) ---
find_package(SDL2 REQUIRED)

# --- Optional: OpenGL ---
option(TS_ENABLE_OPENGL "Build OpenGL backend if available" ON)
option(TS_ENABLE_VULKAN "Build Vulkan backend if available" ON)

set(TS_SOURCES
  src/main.c
  src/core/util.c
  src/core/threadpool.c
  src/platform/platform_sdl.c
  src/render/render.c
  src/render/meshgen.c
  src/game/map.c
  src/game/map_mesh.c
  src/game/prefab.c
  src/game/generator.c
  src/game/autopilot.c
  src/game/particles.c
  src/game/game.c
  src/game/game_menu.c
  src/game/game_settings.c
  src/editor/editor.c
  src/physics/body.c
  src/physics/vehicle.c
  src/physics/collide.c
  src/physics/npc.c
  src/render/sw_renderer.c
  src/render/swfast_renderer.c
)

set(TS_DEFS "")
set(TS_LIBS m)

if(TS_ENABLE_OPENGL)
  find_package(OpenGL QUIET)
  if(OpenGL_FOUND AND EXISTS "${CMAKE_SOURCE_DIR}/src/render/gl_renderer.c")
    list(APPEND TS_SOURCES src/render/gl_renderer.c)
    list(APPEND TS_DEFS TS_HAVE_OPENGL)
    list(APPEND TS_LIBS ${OPENGL_LIBRARIES})
    message(STATUS "OpenGL backend: enabled")
  else()
    message(STATUS "OpenGL backend: disabled (not found or not yet implemented)")
  endif()
endif()

if(TS_ENABLE_VULKAN)
  find_package(Vulkan QUIET)
  if(Vulkan_FOUND AND EXISTS "${CMAKE_SOURCE_DIR}/src/render/vk_renderer.c")
    list(APPEND TS_SOURCES src/render/vk_renderer.c)
    list(APPEND TS_DEFS TS_HAVE_VULKAN)
    list(APPEND TS_LIBS Vulkan::Vulkan)
    message(STATUS "Vulkan backend: enabled")
  else()
    message(STATUS "Vulkan backend: disabled (not found or not yet implemented)")
  endif()
endif()

add_executable(trucksim ${TS_SOURCES})
target_include_directories(trucksim PRIVATE src ${SDL2_INCLUDE_DIRS})
target_compile_definitions(trucksim PRIVATE ${TS_DEFS})
if(TARGET SDL2::SDL2)
  target_link_libraries(trucksim PRIVATE SDL2::SDL2 ${TS_LIBS})
else()
  target_link_libraries(trucksim PRIVATE ${SDL2_LIBRARIES} ${TS_LIBS})
endif()

# --- Headless-Physiktest (ohne SDL) ---
add_executable(simtest tests/simtest.c src/physics/body.c src/physics/vehicle.c src/physics/collide.c src/physics/npc.c src/game/map.c src/game/prefab.c src/game/generator.c src/game/autopilot.c src/core/util.c)
target_include_directories(simtest PRIVATE src)
target_link_libraries(simtest PRIVATE m)

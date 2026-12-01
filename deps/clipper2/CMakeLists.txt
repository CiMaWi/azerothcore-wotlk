#
# This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
#
# This file is free software; as a special exception the author gives
# unlimited permission to copy and/or distribute it, with or without
# modifications, as long as this notice is preserved.
#
# This program is distributed in the hope that it will be useful, but
# WITHOUT ANY WARRANTY, to the extent permitted by law; without even the
# implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
#

# Clipper2 2.0.1 (https://github.com/AngusJohnson/Clipper2, tag Clipper2_2.0.1, commit 21ebba0), Boost Software
# License 1.0 (LICENSE): CPP/Clipper2Lib unchanged. Used by mmaps_generator's stage `pieces` for the margin.
set(clipper2_STAT_SRCS
    src/clipper.engine.cpp
    src/clipper.offset.cpp
    src/clipper.rectclip.cpp
    src/clipper.triangulation.cpp
)

add_library(clipper2 STATIC ${clipper2_STAT_SRCS})

target_include_directories(clipper2
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(clipper2
  PRIVATE
    acore-dependency-interface)

set_target_properties(clipper2
    PROPERTIES
      FOLDER
        "deps")

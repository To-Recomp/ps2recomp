# ps2rt_utf8_manifest(<target>): on Windows, embeds a manifest that makes the process' ANSI code page UTF-8 (Windows 10 1903 and later), so that
# argv, fopen, std::ifstream and std::filesystem all see the same UTF-8 file names (a folder with an accent or a non-Latin letter in the user's
# name; libc++ reads narrow paths as UTF-8, the MSVC and MinGW libraries as the ANSI code page). MSVC merges the manifest file into the one it
# makes; other toolchains need a resource compiler (windres): without one the target is left as it is and only ANSI-representable paths work.
if(WIN32 AND NOT MSVC)
  include(CheckLanguage)
  check_language(RC)
  if(CMAKE_RC_COMPILER)
    enable_language(RC)
  endif()
endif()

# Cache variable: the function is also called from the CMake project the code generator writes, a sibling directory of this one.
set(PS2RT_UTF8_MANIFEST "${CMAKE_CURRENT_LIST_DIR}/win-utf8.manifest" CACHE INTERNAL "")

function(ps2rt_utf8_manifest target)
  if(MSVC)
    target_sources(${target} PRIVATE "${PS2RT_UTF8_MANIFEST}")
  elseif(WIN32 AND CMAKE_RC_COMPILER)
    set(rc "${CMAKE_CURRENT_BINARY_DIR}/win-utf8-${target}.rc")
    file(WRITE "${rc}" "1 24 \"${PS2RT_UTF8_MANIFEST}\"\n")
    target_sources(${target} PRIVATE "${rc}")
  endif()
endfunction()

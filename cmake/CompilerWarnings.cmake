# Interface target carrying the project's warning flags.
# Link it PRIVATEly from first-party targets only (never from public headers),
# so third-party code is not held to these flags.
add_library(bepnp_warnings INTERFACE)

if(MSVC)
  target_compile_options(bepnp_warnings INTERFACE /W4 /permissive-)
  if(BEPNP_WARNINGS_AS_ERRORS)
    target_compile_options(bepnp_warnings INTERFACE /WX)
  endif()
else()
  target_compile_options(bepnp_warnings INTERFACE
    -Wall -Wextra -Wpedantic
    -Wshadow -Wconversion -Wsign-conversion
    -Wnon-virtual-dtor -Wold-style-cast -Woverloaded-virtual)
  if(BEPNP_WARNINGS_AS_ERRORS)
    target_compile_options(bepnp_warnings INTERFACE -Werror)
  endif()
endif()

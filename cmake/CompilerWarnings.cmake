# Strict warnings for every target in this repository.
function(set_project_warnings target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /WX /permissive-)
  else()
    target_compile_options(${target} PRIVATE
      -Wall -Wextra -Wpedantic -Werror
      -Wshadow -Wconversion -Wsign-conversion
      -Wnon-virtual-dtor -Wold-style-cast -Woverloaded-virtual
      -Wdouble-promotion)
  endif()
endfunction()

# Header-only (INTERFACE) libraries cannot carry PRIVATE options, so tests
# and executables that use them call set_project_warnings themselves.

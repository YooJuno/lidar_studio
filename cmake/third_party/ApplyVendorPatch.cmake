include_guard(GLOBAL)

# Copy only the affected files and apply the patch in the build tree. Keep
# the final file timestamps stable when reconfiguring an unchanged build.
function(lidar_apply_vendor_patch upstream overlay patch)
  find_package(Git REQUIRED)
  set(stage "${overlay}.stage")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${patch}")
  foreach(path IN LISTS ARGN)
    configure_file("${upstream}/${path}" "${stage}/${path}" COPYONLY)
  endforeach()
  # Use a nonexistent git directory so an enclosing source checkout's index,
  # attributes and subdirectory paths cannot affect the patch.
  execute_process(COMMAND "${GIT_EXECUTABLE}" "--git-dir=${stage}/.patch-git"
    -c core.autocrlf=false apply --ignore-space-change "${patch}"
    WORKING_DIRECTORY "${stage}" RESULT_VARIABLE result ERROR_VARIABLE errors)
  if(NOT result STREQUAL "0")
    message(FATAL_ERROR "Could not apply ${patch} to ${upstream}\n${errors}")
  endif()
  foreach(path IN LISTS ARGN)
    configure_file("${stage}/${path}" "${overlay}/${path}" COPYONLY)
  endforeach()
endfunction()

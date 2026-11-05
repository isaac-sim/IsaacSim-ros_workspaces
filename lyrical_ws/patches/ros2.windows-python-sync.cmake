# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

if(NOT WIN32)
  return()
endif()

# Lyrical's rosidl_generator_py makes ament's directory copy depend on Python
# source generation only. The same directory also receives typesupport .pyd
# files, which the Windows linker may still hold open when the copy starts.
# Wait until ament_package() has created the sync target, then order it after
# every Python typesupport module for that package. Keep native builds parallel.
function(_isaac_order_python_package_sync)
  get_property(_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
  foreach(_target IN LISTS _targets)
    if(_target MATCHES "^(.+)_s__rosidl_typesupport_")
      set(_sync_target "ament_cmake_python_sync_${CMAKE_MATCH_1}")
      if(TARGET "${_sync_target}")
        add_dependencies("${_sync_target}" "${_target}")
      endif()
    endif()
  endforeach()
endfunction()

cmake_language(DEFER CALL _isaac_order_python_package_sync)

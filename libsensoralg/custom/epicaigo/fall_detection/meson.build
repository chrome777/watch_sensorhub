c = meson.get_compiler('c')
fall_detection_epicaigo_ss = files(
  'src/sensor_fall_detection_api.c'
)

fall_detection_epicaigo_internal_inc = include_directories(
  #os_platform.h
  '../include',
)

libfall_detection = meson.get_compiler('c').find_library(
  'fall_detection',
  dirs : meson.current_source_dir() + '/lib'
)

fall_detection_epicaigo_lib = static_library(
  'fall_detection_epicaigo',
  fall_detection_epicaigo_ss,
  include_directories: [fall_detection_epicaigo_internal_inc, epicaigo_inc],
  dependencies: [platform_epicaigo_dep, libfall_detection]
)

fall_detection_epicaigo_dep = declare_dependency(
  link_with: fall_detection_epicaigo_lib,
  include_directories: [epicaigo_inc],
  dependencies: [platform_epicaigo_dep]
)
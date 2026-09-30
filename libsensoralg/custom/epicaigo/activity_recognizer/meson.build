c = meson.get_compiler('c')
activity_recognizer_epicaigo_ss = files(
  'src/sensor_activity_recognizer_api.c'
)

activity_recognizer_epicaigo_internal_inc = include_directories(
  #os_platform.h
  '../include'
)

libactivity_recognizer = meson.get_compiler('c').find_library(
  'sleep_algo',
  dirs : meson.current_source_dir() + '/lib'
)

activity_recognizer_epicaigo_lib = static_library(
  'activity_recognizer_epicaigo',
  activity_recognizer_epicaigo_ss,
  include_directories: [activity_recognizer_epicaigo_internal_inc, epicaigo_inc],
  dependencies: [platform_epicaigo_dep, libactivity_recognizer]
)

activity_recognizer_epicaigo_dep = declare_dependency(
  link_with: activity_recognizer_epicaigo_lib,
  include_directories: [epicaigo_inc],
  dependencies: [platform_epicaigo_dep]
)
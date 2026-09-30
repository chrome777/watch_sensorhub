twotap_epicaigo_ss = files(
  'src/sensor_twotap_detection_api.c'
)

twotap_epicaigo_internal_inc = include_directories(
  #os_platform.h
  '../include',
)

libgesture = meson.get_compiler('c').find_library(
  'gesture',
  dirs : meson.current_source_dir() + '/lib')

twotap_epicaigo_lib = static_library('twotap_epicaigo',
  twotap_epicaigo_ss,
  include_directories: [twotap_epicaigo_internal_inc, epicaigo_inc],
  dependencies: [platform_epicaigo_dep, libgesture]
)

twotap_epicaigo_dep = declare_dependency(
  link_with: twotap_epicaigo_lib,
  include_directories: [epicaigo_inc],
  dependencies: [platform_epicaigo_dep]
)
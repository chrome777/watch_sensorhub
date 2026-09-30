# method 1: compiled to senorhub app elf, add source files
#fall_detection_ss = ss.source_set()
#fall_detection_ss.add(files(
#  'sensor_fall_detection_api.c'
#))
#libsensoralg_ss.add_all(when: 'CONFIG_ALG_FALL_DETECTION', if_true: fall_detection_ss)

# method 2: compile to static lib, linked by senorhub app elf.

fall_detection_ss = files(
  'sensor_fall_detection_api.c'
)

fall_detection_internal_inc = include_directories(
  '..',
)

fall_detection_lib = static_library('fall_detection',
  fall_detection_ss,
  include_directories: [fall_detection_internal_inc],
  dependencies:  [config_dep, sasos_dep, component_dep]
)

fall_detection_dep = declare_dependency(
  link_with: fall_detection_lib,
  include_directories: [fall_detection_internal_inc],
  dependencies: [config_dep, sasos_dep, component_dep]
)

combined_dependencies += [fall_detection_dep]
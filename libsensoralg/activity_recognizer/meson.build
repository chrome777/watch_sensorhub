# method 1: compiled to senorhub app elf, add source files
#activity_recognizer_ss = ss.source_set()
#activity_recognizer_ss.add(files(
#  'sensor_activity_recognizer_api.c'
#))
#libsensoralg_ss.add_all(when: 'CONFIG_ALG_ACTIVITY_RECOGNIZER', if_true: activity_recognizer_ss)

# method 2: compile to static lib, linked by senorhub app elf.

activity_recognizer_ss = files(
  'sensor_activity_recognizer_api.c'
)

activity_recognizer_internal_inc = include_directories(
  '..'
)

activity_recognizer_lib = static_library('activity_recognizer',
  activity_recognizer_ss,
  include_directories: [activity_recognizer_internal_inc],
  dependencies:  [config_dep, sasos_dep, component_dep]
)

activity_recognizer_dep = declare_dependency(
  link_with: activity_recognizer_lib,
  include_directories: [activity_recognizer_internal_inc],
  dependencies: [config_dep, sasos_dep, component_dep]
)

combined_dependencies += [activity_recognizer_dep]
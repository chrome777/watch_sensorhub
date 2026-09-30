# method 1: compiled to senorhub app elf, add source files
#########################################################################################################

#twotap_detection_ss = ss.source_set()
#twotap_detection_ss.add(files(
#  'sensor_twotap_detection_api.c'
#))
#
#libsensoralg_ss.add_all(when: 'CONFIG_ALG_TWOTAP_DETECTION', if_true: twotap_detection_ss)

##########################################################################################################

# method 2: compile to static lib, linked by senorhub app elf.

twotap_ss = files(
  'sensor_twotap_detection_api.c'
)

twotap_internal_inc = include_directories(
  '..',
)

twotap_lib = static_library('twotap',
  twotap_ss,
  include_directories: [twotap_internal_inc],
  dependencies:  [config_dep, sasos_dep, component_dep]
)

twotap_dep = declare_dependency(
  link_with: twotap_lib,
  include_directories: [twotap_internal_inc],
  dependencies: [config_dep, sasos_dep, component_dep]
)

combined_dependencies += [twotap_dep]
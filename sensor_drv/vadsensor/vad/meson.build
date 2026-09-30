drv_vad_ss = ss.source_set()
drv_vad_ss.add(files(
  'vad_sensor.c'
))

drv_vad_inc = include_directories(
  '.',
  '../'
)

drv_vad_deps = [config_dep]
drv_vad_deps += get_variable('sasos_dep', [])
drv_vad_deps += get_variable('component_dep', [])

drv_vad_lib = static_library('drv_vad',
  drv_vad_ss.all_sources(),
  include_directories: drv_vad_inc,
  dependencies: drv_vad_deps
)

drv_vad_dep = declare_dependency(
  link_with: drv_vad_lib,
  include_directories: drv_vad_inc,
  dependencies: []
)

if is_variable('vad_sensor_ss_dependencies')
  vad_sensor_ss_dependencies += [drv_vad_dep]
else
  combined_dependencies += [drv_vad_dep]
endif

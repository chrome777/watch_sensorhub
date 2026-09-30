drv_w2101_ss = ss.source_set()
drv_w2101_ss.add(files(
  'w2101_drv.c'
))

drv_w2101_inc = include_directories(
  '.',
  '../'
)

drv_w2101_deps = [config_dep]
drv_w2101_deps += get_variable('sasos_dep', [])
drv_w2101_deps += get_variable('component_dep', [])

drv_w2101_lib = static_library('drv_w2101',
  drv_w2101_ss.all_sources(),
  include_directories: drv_w2101_inc,
  dependencies: drv_w2101_deps
)

drv_w2101_dep = declare_dependency(
  link_with: drv_w2101_lib,
  include_directories: drv_w2101_inc,
  dependencies: []
)

if is_variable('psensor_ss_dependencies')
  psensor_ss_dependencies += [drv_w2101_dep]
else
  combined_dependencies += [drv_w2101_dep]
endif

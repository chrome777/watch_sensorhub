drv_w1160_ss = ss.source_set()
drv_w1160_ss.add(files(
  'w1160.c'
))

drv_w1160_inc = include_directories(
  '.',
  '../'
)

drv_w1160_deps = [config_dep]
drv_w1160_deps += get_variable('sasos_dep', [])
drv_w1160_deps += get_variable('component_dep', [])

drv_w1160_lib = static_library('drv_w1160',
  drv_w1160_ss.all_sources(),
  include_directories: drv_w1160_inc,
  dependencies: drv_w1160_deps
)

drv_w1160_dep = declare_dependency(
  link_with: drv_w1160_lib,
  include_directories: drv_w1160_inc,
  dependencies: []
)

if is_variable('als_ss_dependencies')
  als_ss_dependencies += [drv_w1160_dep]
else
  combined_dependencies += [drv_w1160_dep]
endif

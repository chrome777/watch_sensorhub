drv_opt3001_ss = ss.source_set()
drv_opt3001_ss.add(files(
  'opt3001.c'
))

drv_opt3001_inc = include_directories(
  '.',
  '../'
)

drv_opt3001_deps = [config_dep]
drv_opt3001_deps += get_variable('sasos_dep', [])
drv_opt3001_deps += get_variable('component_dep', [])

drv_opt3001_lib = static_library('drv_opt3001',
  drv_opt3001_ss.all_sources(),
  include_directories: drv_opt3001_inc,
  dependencies: drv_opt3001_deps
)

drv_opt3001_dep = declare_dependency(
  link_with: drv_opt3001_lib,
  include_directories: drv_opt3001_inc,
  dependencies: []
)

if is_variable('als_ss_dependencies')
  als_ss_dependencies += [drv_opt3001_dep]
else
  combined_dependencies += [drv_opt3001_dep]
endif

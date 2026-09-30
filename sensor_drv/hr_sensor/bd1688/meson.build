drv_bd1688_ss = ss.source_set()
drv_bd1688_ss.add(files(
  'bd1688.c'
))

drv_bd1688_inc = include_directories(
  '.',
  '../'
)

drv_bd1688_deps = [config_dep]
drv_bd1688_deps += get_variable('sasos_dep', [])
drv_bd1688_deps += get_variable('component_dep', [])

drv_bd1688_lib = static_library('drv_bd1688',
  drv_bd1688_ss.all_sources(),
  include_directories: drv_bd1688_inc,
  dependencies: drv_bd1688_deps
)

drv_bd1688_dep = declare_dependency(
  link_with: drv_bd1688_lib,
  include_directories: drv_bd1688_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_bd1688_dep]
else
  combined_dependencies += [drv_bd1688_dep]
endif

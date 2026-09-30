drv_mspc110_ss = ss.source_set()
drv_mspc110_ss.add(files(
  'mspc110_drv.c',
  'mspc110_reg.c',
  'mspc110_alg_interface.c'
))

drv_mspc110_inc = include_directories(
  '.',
  '../'
)

drv_mspc110_deps = [config_dep]
drv_mspc110_deps += get_variable('sasos_dep', [])
drv_mspc110_deps += get_variable('component_dep', [])

drv_mspc110_lib = static_library('drv_mspc110',
  drv_mspc110_ss.all_sources(),
  include_directories: drv_mspc110_inc,
  dependencies: drv_mspc110_deps
)

drv_mspc110_dep = declare_dependency(
  link_with: drv_mspc110_lib,
  include_directories: drv_mspc110_inc,
  dependencies: []
)

if is_variable('baro_ss_dependencies')
  baro_ss_dependencies += [drv_mspc110_dep]
else
  combined_dependencies += [drv_mspc110_dep]
endif

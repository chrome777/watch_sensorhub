drv_mspc870w_ss = ss.source_set()
drv_mspc870w_ss.add(files(
  'mspc870w_drv.c',
  'mspc870w_reg.c',
  'mspc870w_alg_interface.c'
))

drv_mspc870w_inc = include_directories(
  '.',
  '../'
)

drv_mspc870w_deps = [config_dep]
drv_mspc870w_deps += get_variable('sasos_dep', [])
drv_mspc870w_deps += get_variable('component_dep', [])

drv_mspc870w_lib = static_library('drv_mspc870w',
  drv_mspc870w_ss.all_sources(),
  include_directories: drv_mspc870w_inc,
  dependencies: drv_mspc870w_deps
)

drv_mspc870w_dep = declare_dependency(
  link_with: drv_mspc870w_lib,
  include_directories: drv_mspc870w_inc,
  dependencies: []
)

if is_variable('baro_ss_dependencies')
  baro_ss_dependencies += [drv_mspc870w_dep]
else
  combined_dependencies += [drv_mspc870w_dep]
endif

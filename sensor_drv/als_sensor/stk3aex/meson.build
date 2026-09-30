drv_stk3aex_ss = ss.source_set()
drv_stk3aex_ss.add(files(
  'stk3aex_calibration.c',
  'stk3aex_drv.c',
  'stk3aex_reg.c'
))

drv_stk3aex_inc = include_directories(
  '.',
  '../'
)

drv_stk3aex_deps = [config_dep]
drv_stk3aex_deps += get_variable('sasos_dep', [])
drv_stk3aex_deps += get_variable('component_dep', [])

drv_stk3aex_lib = static_library('drv_stk3aex',
  drv_stk3aex_ss.all_sources(),
  include_directories: drv_stk3aex_inc,
  dependencies: drv_stk3aex_deps
)

drv_stk3aex_dep = declare_dependency(
  link_with: drv_stk3aex_lib,
  include_directories: drv_stk3aex_inc,
  dependencies: []
)

if is_variable('als_ss_dependencies')
  als_ss_dependencies += [drv_stk3aex_dep]
else
  combined_dependencies += [drv_stk3aex_dep]
endif

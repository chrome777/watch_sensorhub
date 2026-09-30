drv_lsm6dsv_ss = ss.source_set()
drv_lsm6dsv_ss.add(files(
  'lsm6dsv_drv.c',
  'lsm6dsv_reg.c'
))

drv_lsm6dsv_inc = include_directories(
  '.',
  '../'
)

drv_lsm6dsv_deps = [config_dep]
drv_lsm6dsv_deps += get_variable('sasos_dep', [])
drv_lsm6dsv_deps += get_variable('component_dep', [])

drv_lsm6dsv_lib = static_library('drv_lsm6dsv',
  drv_lsm6dsv_ss.all_sources(),
  include_directories: drv_lsm6dsv_inc,
  dependencies: drv_lsm6dsv_deps
)

drv_lsm6dsv_dep = declare_dependency(
  link_with: drv_lsm6dsv_lib,
  include_directories: drv_lsm6dsv_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_lsm6dsv_dep]
else
  combined_dependencies += [drv_lsm6dsv_dep]
endif

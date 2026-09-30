drv_lsm6dso_ss = ss.source_set()
drv_lsm6dso_ss.add(files(
  'lsm6dso_drv.c',
  'lsm6dso_reg.c',
  'lsm6dso_step.c',
  'lsm6dso_orientation.c',
  'lsm6dso_wakeup.c'
))

drv_lsm6dso_inc = include_directories(
  '.',
  '../'
)

drv_lsm6dso_deps = [config_dep]
drv_lsm6dso_deps += get_variable('sasos_dep', [])
drv_lsm6dso_deps += get_variable('component_dep', [])

drv_lsm6dso_lib = static_library('drv_lsm6dso',
  drv_lsm6dso_ss.all_sources(),
  include_directories: drv_lsm6dso_inc,
  dependencies: drv_lsm6dso_deps
)

drv_lsm6dso_dep = declare_dependency(
  link_with: drv_lsm6dso_lib,
  include_directories: drv_lsm6dso_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_lsm6dso_dep]
else
  combined_dependencies += [drv_lsm6dso_dep]
endif

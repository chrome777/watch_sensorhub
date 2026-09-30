drv_qmi8658_ss = ss.source_set()
drv_qmi8658_ss.add(files(
  'qmi8658.c'
))

drv_qmi8658_inc = include_directories(
  '.',
  '../'
)

drv_qmi8658_deps = [config_dep]
drv_qmi8658_deps += get_variable('sasos_dep', [])
drv_qmi8658_deps += get_variable('component_dep', [])

drv_qmi8658_lib = static_library('drv_qmi8658',
  drv_qmi8658_ss.all_sources(),
  include_directories: drv_qmi8658_inc,
  dependencies: drv_qmi8658_deps
)

drv_qmi8658_dep = declare_dependency(
  link_with: drv_qmi8658_lib,
  include_directories: drv_qmi8658_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_qmi8658_dep]
else
  combined_dependencies += [drv_qmi8658_dep]
endif

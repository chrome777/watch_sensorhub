drv_da215s_ss = ss.source_set()
drv_da215s_ss.add(files(
  'da21x_gsensor.c',
  'da21x_step.c'
))

drv_da215s_inc = include_directories(
  '.',
  '../'
)

drv_da215s_deps = [config_dep]
drv_da215s_deps += get_variable('sasos_dep', [])
drv_da215s_deps += get_variable('component_dep', [])

drv_da215s_lib = static_library('drv_da215s',
  drv_da215s_ss.all_sources(),
  include_directories: drv_da215s_inc,
  dependencies: drv_da215s_deps
)

drv_da215s_dep = declare_dependency(
  link_with: drv_da215s_lib,
  include_directories: drv_da215s_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_da215s_dep]
else
  combined_dependencies += [drv_da215s_dep]
endif

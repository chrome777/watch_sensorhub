drv_qmax981_ss = ss.source_set()
drv_qmax981_ss.add(files(
  'qmax981.c',
  'qmax981_step.c'
))

drv_qmax981_inc = include_directories(
  '.',
  '../'
)

drv_qmax981_deps = [config_dep]
drv_qmax981_deps += get_variable('sasos_dep', [])
drv_qmax981_deps += get_variable('component_dep', [])

drv_qmax981_lib = static_library('drv_qmax981',
  drv_qmax981_ss.all_sources(),
  include_directories: drv_qmax981_inc,
  dependencies: drv_qmax981_deps
)

drv_qmax981_dep = declare_dependency(
  link_with: drv_qmax981_lib,
  include_directories: drv_qmax981_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_qmax981_dep]
else
  combined_dependencies += [drv_qmax981_dep]
endif

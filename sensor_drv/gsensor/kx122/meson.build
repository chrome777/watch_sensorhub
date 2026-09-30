drv_kx122_ss = ss.source_set()
drv_kx122_ss.add(files(
  'kx122_drv.c',
))

drv_kx122_inc = include_directories(
  '.',
  '../'
)

drv_kx122_deps = [config_dep]
drv_kx122_deps += get_variable('sasos_dep', [])
drv_kx122_deps += get_variable('component_dep', [])

drv_kx122_lib = static_library('drv_kx122',
  drv_kx122_ss.all_sources(),
  include_directories: drv_kx122_inc,
  dependencies: drv_kx122_deps
)

drv_kx122_dep = declare_dependency(
  link_with: drv_kx122_lib,
  include_directories: drv_kx122_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_kx122_dep]
else
  combined_dependencies += [drv_kx122_dep]
endif

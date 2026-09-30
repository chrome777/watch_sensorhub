drv_nst117_ss = ss.source_set()
drv_nst117_ss.add(files(
  'nst117.c'
))

drv_nst117_inc = include_directories(
  '.',
  '../'
)

drv_nst117_deps = [config_dep]
drv_nst117_deps += get_variable('sasos_dep', [])
drv_nst117_deps += get_variable('component_dep', [])

drv_nst117_lib = static_library('drv_nst117',
  drv_nst117_ss.all_sources(),
  include_directories: drv_nst117_inc,
  dependencies: drv_nst117_deps
)

drv_nst117_dep = declare_dependency(
  link_with: drv_nst117_lib,
  include_directories: drv_nst117_inc,
  dependencies: []
)

if is_variable('temp_ss_dependencies')
  temp_ss_dependencies += [drv_nst117_dep]
else
  combined_dependencies += [drv_nst117_dep]
endif

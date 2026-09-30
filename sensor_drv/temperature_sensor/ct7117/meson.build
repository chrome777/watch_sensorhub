drv_ct7117_ss = ss.source_set()
drv_ct7117_ss.add(files(
  'ct7117.c'
))

drv_ct7117_inc = include_directories(
  '.',
  '../'
)

drv_ct7117_deps = [config_dep]
drv_ct7117_deps += get_variable('sasos_dep', [])
drv_ct7117_deps += get_variable('component_dep', [])

drv_ct7117_lib = static_library('drv_ct7117',
  drv_ct7117_ss.all_sources(),
  include_directories: drv_ct7117_inc,
  dependencies: drv_ct7117_deps
)

drv_ct7117_dep = declare_dependency(
  link_with: drv_ct7117_lib,
  include_directories: drv_ct7117_inc,
  dependencies: []
)

if is_variable('temp_ss_dependencies')
  temp_ss_dependencies += [drv_ct7117_dep]
else
  combined_dependencies += [drv_ct7117_dep]
endif

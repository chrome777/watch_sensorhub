drv_hrs3300_ss = ss.source_set()
drv_hrs3300_ss.add(files(
  'hrs3300.c',
  'hrs330x.c'
))

drv_hrs3300_inc = include_directories(
  '.',
  '../'
)

drv_hrs3300_deps = [config_dep]
drv_hrs3300_deps += get_variable('sasos_dep', [])
drv_hrs3300_deps += get_variable('component_dep', [])

drv_hrs3300_lib = static_library('drv_hrs3300',
  drv_hrs3300_ss.all_sources(),
  include_directories: drv_hrs3300_inc,
  dependencies: drv_hrs3300_deps
)

drv_hrs3300_dep = declare_dependency(
  link_with: drv_hrs3300_lib,
  include_directories: drv_hrs3300_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_hrs3300_dep]
else
  combined_dependencies += [drv_hrs3300_dep]
endif

drv_stk8321_ss = ss.source_set()
drv_stk8321_ss.add(files(
  'stk8321.c'
))

drv_stk8321_inc = include_directories(
  '.',
  '../'
)

drv_stk8321_deps = [config_dep]
drv_stk8321_deps += get_variable('sasos_dep', [])
drv_stk8321_deps += get_variable('component_dep', [])

drv_stk8321_lib = static_library('drv_stk8321',
  drv_stk8321_ss.all_sources(),
  include_directories: drv_stk8321_inc,
  dependencies: drv_stk8321_deps
)

drv_stk8321_dep = declare_dependency(
  link_with: drv_stk8321_lib,
  include_directories: drv_stk8321_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_stk8321_dep]
else
  combined_dependencies += [drv_stk8321_dep]
endif

drv_stk33562_ss = ss.source_set()
drv_stk33562_ss.add(files(
  'stk33562.c'
))

drv_stk33562_inc = include_directories(
  '.',
  '../'
)

drv_stk33562_deps = [config_dep]
drv_stk33562_deps += get_variable('sasos_dep', [])
drv_stk33562_deps += get_variable('component_dep', [])

drv_stk33562_lib = static_library('drv_stk33562',
  drv_stk33562_ss.all_sources(),
  include_directories: drv_stk33562_inc,
  dependencies: drv_stk33562_deps
)

drv_stk33562_dep = declare_dependency(
  link_with: drv_stk33562_lib,
  include_directories: drv_stk33562_inc,
  dependencies: []
)

if is_variable('_3in1_ss_dependencies')
  _3in1_ss_dependencies += [drv_stk33562_dep]
else
  combined_dependencies += [drv_stk33562_dep]
endif

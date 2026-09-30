drv_stk68960_ss = ss.source_set()
drv_stk68960_ss.add(files(
  'stk68960.c',
  'stk68960_common.c'
))

drv_stk68960_inc = include_directories(
  '.',
  '../'
)

drv_stk68960_deps = [config_dep]
drv_stk68960_deps += get_variable('sasos_dep', [])
drv_stk68960_deps += get_variable('component_dep', [])

drv_stk68960_lib = static_library('drv_stk68960',
  drv_stk68960_ss.all_sources(),
  include_directories: drv_stk68960_inc,
  dependencies: drv_stk68960_deps
)

drv_stk68960_dep = declare_dependency(
  link_with: drv_stk68960_lib,
  include_directories: drv_stk68960_inc,
  dependencies: []
)

if is_variable('uv_ss_dependencies')
  uv_ss_dependencies += [drv_stk68960_dep]
else
  combined_dependencies += [drv_stk68960_dep]
endif

drv_stk31860_ss = ss.source_set()
drv_stk31860_ss.add(files(
  'stk31860.c'
))

drv_stk31860_inc = include_directories(
  '.',
  '../'
)

drv_stk31860_deps = [config_dep]
drv_stk31860_deps += get_variable('sasos_dep', [])
drv_stk31860_deps += get_variable('component_dep', [])

drv_stk31860_lib = static_library('drv_stk31860',
  drv_stk31860_ss.all_sources(),
  include_directories: drv_stk31860_inc,
  dependencies: drv_stk31860_deps
)

drv_stk31860_dep = declare_dependency(
  link_with: drv_stk31860_lib,
  include_directories: drv_stk31860_inc,
  dependencies: []
)

if is_variable('als_ss_dependencies')
  als_ss_dependencies += [drv_stk31860_dep]
else
  combined_dependencies += [drv_stk31860_dep]
endif

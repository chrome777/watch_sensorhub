drv_stk38860_ss = ss.source_set()
drv_stk38860_ss.add(files(
  'stk38860.c'
))

drv_stk38860_inc = include_directories(
  '.',
  '../'
)

drv_stk38860_deps = [config_dep]
drv_stk38860_deps += get_variable('sasos_dep', [])
drv_stk38860_deps += get_variable('component_dep', [])

drv_stk38860_lib = static_library('drv_stk38860',
  drv_stk38860_ss.all_sources(),
  include_directories: drv_stk38860_inc,
  dependencies: drv_stk38860_deps
)

drv_stk38860_dep = declare_dependency(
  link_with: drv_stk38860_lib,
  include_directories: drv_stk38860_inc,
  dependencies: []
)

if is_variable('uv_ss_dependencies')
  uv_ss_dependencies += [drv_stk38860_dep]
else
  combined_dependencies += [drv_stk38860_dep]
endif

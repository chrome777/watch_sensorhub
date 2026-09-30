drv_stk71263_ss = ss.source_set()
drv_stk71263_ss.add(files(
  'stk71263.c'
))

drv_stk71263_inc = include_directories(
  '.',
  '../'
)

drv_stk71263_deps = [config_dep]
drv_stk71263_deps += get_variable('sasos_dep', [])
drv_stk71263_deps += get_variable('component_dep', [])

drv_stk71263_lib = static_library('drv_stk71263',
  drv_stk71263_ss.all_sources(),
  include_directories: drv_stk71263_inc,
  dependencies: drv_stk71263_deps
)

drv_stk71263_dep = declare_dependency(
  link_with: drv_stk71263_lib,
  include_directories: drv_stk71263_inc,
  dependencies: []
)

if is_variable('baro_ss_dependencies')
  baro_ss_dependencies += [drv_stk71263_dep]
else
  combined_dependencies += [drv_stk71263_dep]
endif

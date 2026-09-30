drv_lps22hhtr_ss = ss.source_set()
drv_lps22hhtr_ss.add(files(
  'lps22hhtr_drv.c',
  'LPS22HHTR_common.c'
))

drv_lps22hhtr_inc = include_directories(
  '.',
  '../'
)

drv_lps22hhtr_deps = [config_dep]
drv_lps22hhtr_deps += get_variable('sasos_dep', [])
drv_lps22hhtr_deps += get_variable('component_dep', [])

drv_lps22hhtr_lib = static_library('drv_lps22hhtr',
  drv_lps22hhtr_ss.all_sources(),
  include_directories: drv_lps22hhtr_inc,
  dependencies: drv_lps22hhtr_deps
)

drv_lps22hhtr_dep = declare_dependency(
  link_with: drv_lps22hhtr_lib,
  include_directories: drv_lps22hhtr_inc,
  dependencies: []
)

if is_variable('baro_ss_dependencies')
  baro_ss_dependencies += [drv_lps22hhtr_dep]
else
  combined_dependencies += [drv_lps22hhtr_dep]
endif

drv_qmc6308_ss = ss.source_set()
drv_qmc6308_ss.add(files(
  'qmc6308.c'
))

drv_qmc6308_inc = include_directories(
  '.',
  '../'
)

libqst = meson.get_compiler('c').find_library('qst', dirs : meson.current_source_dir() + '/lib')

drv_qmc6308_deps = [config_dep, libqst]
drv_qmc6308_deps += get_variable('sasos_dep', [])
drv_qmc6308_deps += get_variable('component_dep', [])

drv_qmc6308_lib = static_library('drv_qmc6308',
  drv_qmc6308_ss.all_sources(),
  include_directories: drv_qmc6308_inc,
  dependencies: drv_qmc6308_deps
)

drv_qmc6308_dep = declare_dependency(
  link_with: drv_qmc6308_lib,
  include_directories: drv_qmc6308_inc,
  dependencies: []
)

if is_variable('msensor_ss_dependencies')
  msensor_ss_dependencies += [drv_qmc6308_dep]
else
  combined_dependencies += [drv_qmc6308_dep]
endif

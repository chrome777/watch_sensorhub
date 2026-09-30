drv_nst112_ss = ss.source_set()
drv_nst112_ss.add(files(
  'nst112.c'
))

drv_nst112_inc = include_directories(
  '.',
  '../'
)

drv_nst112_deps = [config_dep]
drv_nst112_deps += get_variable('sasos_dep', [])
drv_nst112_deps += get_variable('component_dep', [])

drv_nst112_lib = static_library('drv_nst112',
  drv_nst112_ss.all_sources(),
  include_directories: drv_nst112_inc,
  dependencies: drv_nst112_deps
)

drv_nst112_dep = declare_dependency(
  link_with: drv_nst112_lib,
  include_directories: drv_nst112_inc,
  dependencies: []
)

if is_variable('temp_ss_dependencies')
  temp_ss_dependencies += [drv_nst112_dep]
else
  combined_dependencies += [drv_nst112_dep]
endif

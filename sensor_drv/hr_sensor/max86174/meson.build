drv_max86174_ss = ss.source_set()

drv_max86174_ss.add(files(
#  'max86174Asample20230215.c',
  'vitasync_drv_heart.c',
  'max86174_main.c',
))

drv_max86174_inc = include_directories(
  '.',
  '../',
  '../../gsensor/kx122',
)

c = meson.get_compiler('c')
#hr_lib_dir = meson.current_source_dir() + '/max86174_lib/sensorhub_alg_riscv'
#libhr = c.find_library('hrd_v6602_riscv_1226_o3', dirs : hr_lib_dir)

#drv_max86174_deps = [config_dep, libhr]
drv_max86174_deps = [config_dep]
drv_max86174_deps += get_variable('sasos_dep', [])
drv_max86174_deps += get_variable('component_dep', [])

drv_max86174_lib = static_library('drv_max86174',
  drv_max86174_ss.all_sources(),
  include_directories: drv_max86174_inc,
  dependencies: drv_max86174_deps
)

drv_max86174_dep = declare_dependency(
  link_with: drv_max86174_lib,
  include_directories: drv_max86174_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_max86174_dep]
else
  combined_dependencies += [drv_max86174_dep]
endif
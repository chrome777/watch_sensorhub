drv_hx3918_ss = ss.source_set()
drv_hx3918_ss.add(files(
  'hx3918.c',
  'hx3918_check_touch.c',
  'hx3918_factory_test.c',
  'hx3918_hrs_agc.c',
  'hx3918_hrv_agc.c',
  'hx3918_spo2_agc.c',
  'hx3918_prox.c',
  'hx3918_main.c'
))

drv_hx3918_inc = include_directories(
  '.',
  '../'
)

c = meson.get_compiler('c')
hx3918_lib_dir_name = 'hx3918_lib/sensorhub_alg_riscv'

libhx3918_hrs_hrv = c.find_library('riscv_3918_hrs_20260617_v2.3',
                                dirs : meson.current_source_dir() + '/' + hx3918_lib_dir_name)

libhx3918_spo2 = c.find_library('riscv_spo2_20260617_v2.6',
                                dirs : meson.current_source_dir() + '/' + hx3918_lib_dir_name)

drv_hx3918_deps = [config_dep, libhx3918_hrs_hrv, libhx3918_spo2]
drv_hx3918_deps += get_variable('sasos_dep', [])
drv_hx3918_deps += get_variable('component_dep', [])

drv_hx3918_lib = static_library('drv_hx3918',
  drv_hx3918_ss.all_sources(),
  include_directories: drv_hx3918_inc,
  dependencies: drv_hx3918_deps
)

drv_hx3918_dep = declare_dependency(
  link_with: drv_hx3918_lib,
  include_directories: drv_hx3918_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_hx3918_dep]
else
  combined_dependencies += [drv_hx3918_dep]
endif

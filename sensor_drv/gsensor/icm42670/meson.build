drv_icm42670_ss = ss.source_set()
drv_icm42670_ss.add(files(
  'icm42670_driver.c',
  'icm42670_pedometer.c',
  'inv_imu_apex.c',
  'inv_imu_selftest.c',
  'inv_imu_transport.c'
))

drv_icm42670_inc = include_directories(
  '.',
  '../'
)

drv_icm42670_deps = [config_dep]
drv_icm42670_deps += get_variable('sasos_dep', [])
drv_icm42670_deps += get_variable('component_dep', [])

drv_icm42670_lib = static_library('drv_icm42670',
  drv_icm42670_ss.all_sources(),
  include_directories: drv_icm42670_inc,
  dependencies: drv_icm42670_deps
)

drv_icm42670_dep = declare_dependency(
  link_with: drv_icm42670_lib,
  include_directories: drv_icm42670_inc,
  dependencies: []
)

if is_variable('acc_ss_dependencies')
  acc_ss_dependencies += [drv_icm42670_dep]
else
  combined_dependencies += [drv_icm42670_dep]
endif

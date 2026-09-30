drv_vc9202_ss = ss.source_set()
drv_vc9202_ss.add(files(
  'vc9202.c',
  'vc9202_driver.c',
  'vc9202_driver_testmode.c',
  'vc9202_user.c',
  'vc9202_user_debug.c'
))

drv_vc9202_inc = include_directories(
  '.',
  '../'
)

drv_vc9202_deps = [config_dep]
drv_vc9202_deps += get_variable('sasos_dep', [])
drv_vc9202_deps += get_variable('component_dep', [])

drv_vc9202_lib = static_library('drv_vc9202',
  drv_vc9202_ss.all_sources(),
  include_directories: drv_vc9202_inc,
  dependencies: drv_vc9202_deps
)

drv_vc9202_dep = declare_dependency(
  link_with: drv_vc9202_lib,
  include_directories: drv_vc9202_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_vc9202_dep]
else
  combined_dependencies += [drv_vc9202_dep]
endif

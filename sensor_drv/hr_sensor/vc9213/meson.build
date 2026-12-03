drv_vc9213_ss = ss.source_set()
drv_vc9213_ss.add(files(
  'vc9213.c',
  'vc921x_driver.c',
  'vc921x_core.c',
  'vc921x_user_app.c',
  'vc921x_original_data_send.c'
))

drv_vc9213_inc = include_directories(
  '.',
  '../'
)

lib_dir = meson.current_source_dir() + '/vc9213_lib/sensorhub_alg_riscv'

libhr = compiler_c.find_library('hr_H102ed20_ASR3660_NA_01', dirs : lib_dir)
libspo2 = compiler_c.find_library('spo2_VC9213A2_int_limte_ASR3660_NA_01', dirs : lib_dir)
libbio = compiler_c.find_library('BIO_V151_ASR3660_NA_01', dirs : lib_dir)
libstress = compiler_c.find_library('StressEst_V107H_ASR3660_NA_01', dirs : lib_dir)
libhrv = compiler_c.find_library('HRV6_16bit_int_ASR3660_NA_03', dirs : lib_dir)

drv_vc9213_deps = [config_dep, libhr, libspo2, libbio, libstress, libhrv]
drv_vc9213_deps += get_variable('sasos_dep', [])
drv_vc9213_deps += get_variable('component_dep', [])

drv_vc9213_lib = static_library('drv_vc9213',
  drv_vc9213_ss.all_sources(),
  include_directories: drv_vc9213_inc,
  dependencies: drv_vc9213_deps
)

drv_vc9213_dep = declare_dependency(
  link_with: drv_vc9213_lib,
  include_directories: drv_vc9213_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_vc9213_dep]
else
  combined_dependencies += [drv_vc9213_dep]
endif

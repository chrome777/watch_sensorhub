drv_pah815x_ss = ss.source_set()

subdir('pah_cap_factory_test')
subdir('pah_factory_test')
subdir('pah_sensor')
subdir('PXI_MAIN')

drv_pah815x_ss.add_all(pah_cap_factory_test_ss)
drv_pah815x_ss.add_all(pah_factory_test_ss)
drv_pah815x_ss.add_all(pah_sensor_ss)
drv_pah815x_ss.add_all(PXI_MAIN_ss)

drv_pah815x_ss.add(files(
  'pah8151hu.c',
  'pah8151hu_down_sample.c'
))

drv_pah815x_inc = include_directories(
  '.',
  'pah',
  'pah_cap_factory_test',
  'pah_factory_test',
  'pah_sensor',
  'PXI_ALG/HRD/V660_pre06',
  'PXI_ALG/HRD/v307009',
  'PXI_ALG/HRV/V2035',
  'PXI_ALG/One_key_measurement',
  'PXI_ALG/RR/V308',
  'PXI_ALG/SpO2/V703',
  '../'
)

hr_lib_dir = meson.current_source_dir() + '/pah815x_lib/sensorhub_alg_riscv'

libhr = compiler_c.find_library('hrd_v6602_riscv_1226_o3', dirs : hr_lib_dir + '/HRD/V660_pre06')
libstatichr = compiler_c.find_library('ofn_v307009#4_riscv_v0114_O3', dirs : hr_lib_dir + '/HRD/v307009')
libspo2 = compiler_c.find_library('spo2_v703_1#1_riscv_0116_O3', dirs : hr_lib_dir + '/SPO2/v703')
libsdnn = compiler_c.find_library('sdnn_v2035#1_riscv_0114_O3', dirs : hr_lib_dir + '/HRV/V2035')
librr = compiler_c.find_library('rri_v3080#2_riscv_0114_O3', dirs : hr_lib_dir + '/RR/V308')

drv_pah815x_deps = [config_dep, libhr, libstatichr, libspo2, libsdnn, librr]
drv_pah815x_deps += get_variable('sasos_dep', [])
drv_pah815x_deps += get_variable('component_dep', [])
drv_pah815x_deps += get_variable('hrv_service_dep', [])

drv_pah815x_lib = static_library('drv_pah815x',
  drv_pah815x_ss.all_sources(),
  include_directories: drv_pah815x_inc,
  dependencies: drv_pah815x_deps
)

drv_pah815x_dep = declare_dependency(
  link_with: drv_pah815x_lib,
  include_directories: drv_pah815x_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_pah815x_dep]
else
  combined_dependencies += [drv_pah815x_dep]
endif

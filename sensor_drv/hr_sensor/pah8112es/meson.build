drv_pah8112es_ss = ss.source_set()

subdir('PAH_MAIN')
subdir('PAH8112')
subdir('PxiAlg')

drv_pah8112es_ss.add_all(PAH_MAIN_ss)
drv_pah8112es_ss.add_all(PAH8112_ss)
#drv_pah8112es_ss.add_all(PxiAlg_ss)

drv_pah8112es_ss.add(files(
  'pah8112es.c',
  'pah_accelerometer.c'
))

drv_pah8112es_inc = include_directories(
  '.',
  'PAH_MAIN',
  'PAH8112',
  'PxiAlg/HR/v5601',
  'PxiAlg/HR/v307009',
  'PxiAlg/HRV/V6033',
  'PxiAlg/PIVP/v300',
  'PxiAlg/RR/V13_21',
  'PxiAlg/RRI/v3022',
  'PxiAlg/SPO2/v701',
  '../'
)

hr_lib_dir = meson.current_source_dir() + '/pah8112es_lib/sensorhub_alg_riscv'

libhr = compiler_c.find_library('hrd_v5601p04_6_riscv_Ofast_stack', dirs : hr_lib_dir + '/HR/v5601')
libstatichr = compiler_c.find_library('ofn_v307009_4_riscv_Ofast_stack', dirs : hr_lib_dir + '/HR/v307009')
libspo2 = compiler_c.find_library('spo2_v701_0_2_riscv_Ofast_stack', dirs : hr_lib_dir + '/SPO2/v701')
librri = compiler_c.find_library('rri_v3022_4_riscv_Ofast_stack', dirs : hr_lib_dir + '/RRI/v3022')
libsdnn = compiler_c.find_library('sdnn_v6033_0_riscv_Ofast_stack', dirs : hr_lib_dir + '/HRV/V6033')
librr = compiler_c.find_library('rr_13_21_7_riscv_Ofast_stack', dirs : hr_lib_dir + '/RR/V13_21')
libvp = compiler_c.find_library('bp_v301_5_riscv_Ofast_stack', dirs : hr_lib_dir + '/PIVP/v300')

drv_pah8112es_deps = [config_dep, libhr, libstatichr, libspo2, librri, libsdnn, librr, libvp]
drv_pah8112es_deps += get_variable('sasos_dep', [])
drv_pah8112es_deps += get_variable('component_dep', [])
drv_pah8112es_deps += get_variable('hrv_service_dep', [])

drv_pah8112es_lib = static_library('drv_pah8112es',
  drv_pah8112es_ss.all_sources(),
  include_directories: drv_pah8112es_inc,
  dependencies: drv_pah8112es_deps
)

drv_pah8112es_dep = declare_dependency(
  link_with: drv_pah8112es_lib,
  include_directories: drv_pah8112es_inc,
  dependencies: []
)

if is_variable('hr_ss_dependencies')
  hr_ss_dependencies += [drv_pah8112es_dep]
else
  combined_dependencies += [drv_pah8112es_dep]
endif

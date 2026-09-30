hrv_service_ss = ss.source_set()
hrv_service_ss.add(files(
  'hrv_service.c',
  'stress_estimate.c'
))

#hrv_ss.add_all(when: 'CONFIG_HRV_SERVICE_ALGO', if_true: hrv_service_ss)

hrv_service_ss_inc = include_directories(
  '.'
)

hrv_service_lib = static_library('hrv_service',
  hrv_service_ss.all_sources(),
  include_directories: hrv_service_ss_inc,
  dependencies: [config_dep, sasos_dep, component_dep]
)

hrv_service_dep = declare_dependency(
  link_with: hrv_service_lib,
  include_directories: hrv_service_ss_inc,
  dependencies: []
)

combined_dependencies += [hrv_service_dep]
#all_inc += hrv_service_ss_inc

msensor_ss_dependencies = []

if config_data.has('CONFIG_QMC6308')
  subdir('qmc6308')
endif

msensor_ss.add(files(
  'msensor_list.c'
))

msensor_ss_inc = include_directories(
  '.'
)

combined_dependencies += [msensor_ss_dependencies]
all_inc += [msensor_ss_inc]

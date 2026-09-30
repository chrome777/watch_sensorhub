psensor_ss_dependencies = []

if config_data.has('CONFIG_W2101')
  subdir('w2101')
endif

psensor_ss.add(files(
  'psensor_list.c'
))

psensor_ss_inc = include_directories(
  '.'
)

combined_dependencies += [psensor_ss_dependencies]
all_inc += [psensor_ss_inc]

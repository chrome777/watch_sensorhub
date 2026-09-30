temp_ss_dependencies = []

if config_data.has('CONFIG_CT7117')
  subdir('ct7117')
endif

if config_data.has('CONFIG_NST112')
  subdir('nst112')
endif

if config_data.has('CONFIG_NST117')
  subdir('nst117')
endif

temp_ss.add(files(
  'temperature_sensor_list.c'
))

temp_ss_inc = include_directories(
  '.'
)

combined_dependencies += [temp_ss_dependencies]
all_inc += [temp_ss_inc]

vad_sensor_ss_dependencies = []

if config_data.get('CONFIG_VAD_SENSOR', 0) == 1
  subdir('vad')
endif

vad_sensor_ss.add(files(
  'vad_sensor_list.c'
))

vad_sensor_ss_inc = include_directories(
  '.'
)

combined_dependencies += [vad_sensor_ss_dependencies]
all_inc += [vad_sensor_ss_inc]

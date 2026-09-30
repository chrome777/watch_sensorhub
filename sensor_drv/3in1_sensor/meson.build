_3in1_ss_dependencies = []

if config_data.has('CONFIG_STK33562')
  subdir('stk33562')
endif

_3in1_ss.add(files(
  '3in1_sensor_list.c'
))

_3in1_ss_inc = include_directories(
  '.'
)

combined_dependencies += [_3in1_ss_dependencies]
all_inc += [_3in1_ss_inc]

acc_ss_dependencies = []

if config_data.has('CONFIG_DA215S')
  subdir('da215s')
endif

if config_data.has('CONFIG_ICM42670')
  subdir('icm42670')
endif

if config_data.has('CONFIG_LSM6DSO')
  subdir('lsm6dso')
endif

if config_data.has('CONFIG_LSM6DSV')
  subdir('lsm6dsv')
endif

if config_data.has('CONFIG_QMA6100P')
  subdir('qma6100p')
endif

if config_data.has('CONFIG_QMI8658')
  subdir('qmi8658')
endif

if config_data.has('CONFIG_STK8321')
  subdir('stk8321')
endif

if config_data.has('CONFIG_PPG_ACCEL_KX122')
  subdir('kx122')
endif

acc_ss.add(files(
  'accel_sensor_list.c'
))

acc_ss_inc = include_directories(
  '.'
)

combined_dependencies += [acc_ss_dependencies]
all_inc += [acc_ss_inc]

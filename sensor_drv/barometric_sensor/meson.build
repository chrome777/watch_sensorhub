baro_ss_dependencies = []

if config_data.has('CONFIG_LPS22HHTR')
  subdir('lps22hhtr')
endif

if config_data.has('CONFIG_MSPC110')
  subdir('mspc110')
endif

if config_data.has('CONFIG_MSPC870W')
  subdir('mspc870w')
endif

if config_data.has('CONFIG_STK71263')
  subdir('stk71263')
endif

baro_ss.add(files(
  'barometric_sensor_list.c'
))

baro_ss_inc = include_directories(
  '.'
)

combined_dependencies += [baro_ss_dependencies]
all_inc += [baro_ss_inc]

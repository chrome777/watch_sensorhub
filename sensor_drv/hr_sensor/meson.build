hr_ss_dependencies = []

if config_data.get('CONFIG_BD1688', 0) == 1
  subdir('bd1688')
endif

if config_data.get('CONFIG_HRS3300', 0) == 1
  subdir('hrs3300')
endif

if config_data.get('CONFIG_HX3918', 0) == 1
  subdir('hx3918')
endif

if config_data.get('CONFIG_PAH8151HU', 0) == 1
  subdir('pah815x')
endif

if config_data.get('CONFIG_PAH8112ES', 0) == 1
  subdir('pah8112es')
endif

if config_data.get('CONFIG_VC9202', 0) == 1
  subdir('vc9202')
endif

if config_data.get('CONFIG_VC9213', 0) == 1
  subdir('vc9213')
endif

if config_data.get('CONFIG_MAX86174', 0) == 1
  subdir('max86174')
endif

hr_ss.add(files(
  'hr_sensor_list.c'
))

hr_ss_inc = include_directories(
  '.'
)

combined_dependencies += [hr_ss_dependencies]
all_inc += [hr_ss_inc]

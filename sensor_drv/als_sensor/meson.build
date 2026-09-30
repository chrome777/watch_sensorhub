als_ss_dependencies = []

if config_data.has('CONFIG_OPT3001')
  subdir('opt3001')
endif

if config_data.has('CONFIG_STK3AEX')
  subdir('stk3aex')
endif

if config_data.has('CONFIG_STK31860')
  subdir('stk31860')
endif

if config_data.has('CONFIG_W1160')
  subdir('w1160')
endif

als_ss.add(files(
  'als_list.c'
))

als_ss_inc = include_directories(
  '.'
)

combined_dependencies += [als_ss_dependencies]
all_inc += [als_ss_inc]

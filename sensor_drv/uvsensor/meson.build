uv_ss_dependencies = []

if config_data.get('CONFIG_STK38860', 0) == 1
  subdir('stk38860')
endif

if config_data.get('CONFIG_STK68960_UV', 0) == 1
  subdir('stk68960')
endif

uv_ss.add(files(
  'uv_sensor_list.c'
))

uv_ss_inc = include_directories(
  '.'
)

combined_dependencies += [uv_ss_dependencies]
all_inc += [uv_ss_inc]

#uv_ss = ss.source_set()
#uv_ss_dependencies = []
#
#if config_data.has('CONFIG_STK38860') and config_data.get('CONFIG_STK38860') == 1
#  subdir('stk38860')
#endif
#
#if config_data.has('CONFIG_STK68960_UV') and config_data.get('CONFIG_STK68960_UV') == 1
#  subdir('stk68960')
#endif
#
#uv_ss.add(files(
#  'uv_sensor_list.c'
#))
#
#uv_ss_inc = include_directories(
#  '.',
#)
#
#uv_lib = static_library('drv_uv',
#  uv_ss.all_sources(),
#  include_directories: [uv_ss_inc],
#  dependencies: [config_dep, uv_ss_dependencies]
#)
#
#uv_dep = declare_dependency(
#  link_with: uv_lib,
#  include_directories: [uv_ss_inc],
#  dependencies: []
#)
#
#combined_dependencies += [uv_dep]
#all_inc += uv_ss_inc

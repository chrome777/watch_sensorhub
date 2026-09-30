custom_rpc_ss = ss.source_set()
custom_rpc_ss.add(files(
  'sensorhub_rpc_client_custom.c',
  'sensorhub_rpc_server_custom.c'
))

custom_rpc_inc = include_directories(
  '.'
)

#custom_rpc_lib = static_library('custom_rpc',
#  custom_rpc_ss,
#  include_directories: [custom_rpc_inc],
#  dependencies: [config_dep]
#)
#
#custom_rpc_dep = declare_dependency(
#  link_with: custom_rpc_lib,
#  include_directories: [custom_rpc_inc],
#  dependencies: [config_dep]
#)
#
#combined_dependencies += [custom_rpc_dep]

# 库模式下不会自动替换弱定义函数
src_ss.add_all(custom_rpc_ss)

all_inc += [custom_rpc_inc]

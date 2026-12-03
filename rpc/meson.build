#rpc_ss = ss.source_set()
#rpc_ss.add(files(
#  'sensorhub_rpc_client.c',
#  'sensorhub_rpc_server.c',
#))
#all_inc += include_directories(
#  'include',
#)

shub_rpc_ss = ss.source_set()
shub_rpc_ss.add(files(
  'sensorhub_rpc_client.c',
  'sensorhub_rpc_server.c',
))

shub_rpc_inc = include_directories(
  'include',
  '../sensor_drv/barometric_sensor',
  '../sensor_drv/hr_sensor',
  '../libsensoralg/sleep',
  '../watchhal',
  '../watchhal/blood_glucose',
  '../watchhal/blood_pressure',
  '../watchhal/sensorhub_24h',
)

shub_rpc_lib = static_library('shub_rpc',
  shub_rpc_ss.all_sources(),
  include_directories: [shub_rpc_inc],
  dependencies: [config_dep, component_dep, sasos_dep]
)

shub_rpc_dep = declare_dependency(
  link_with: shub_rpc_lib,
  include_directories: [shub_rpc_inc],
  dependencies: [config_dep, component_dep, sasos_dep]
)

combined_dependencies += [shub_rpc_dep]
all_inc += shub_rpc_inc

algo_simulator_ss = files(
  'algo_simulator.c'
)

algo_simulator_inc = include_directories(
  '.',
)

algo_simulator_lib = static_library('algo_simulator',
  [algo_simulator_ss],
  include_directories: [algo_simulator_inc],
  dependencies: [config_dep, sasos_dep]
)

algo_simulator_dep = declare_dependency(
  link_with: [algo_simulator_lib],
  include_directories: [algo_simulator_inc],
  dependencies: [config_dep, sasos_dep]
)

if config_data.has('CONFIG_TEST_ALGO_SIMULATOR') and config_data.get('CONFIG_TEST_ALGO_SIMULATOR') == 1
  combined_dependencies += [algo_simulator_dep]
endif

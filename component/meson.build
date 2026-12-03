component_ss = ss.source_set()

component_ss.add(files(
  'lv_ll.c',
  'lv_tsrb.c',
  'circular_dataset/circular_dataset.c',
))

#all_inc += include_directories(
#  'include',
#)

component_ss = files(
  'lv_ll.c',
  'lv_tsrb.c',
  'circular_dataset/circular_dataset.c',
)

component_internal_inc = include_directories(
  'include',
)

component_lib = static_library('component',
  component_ss,
  include_directories: [component_internal_inc],
  dependencies:  [config_dep, sasos_dep]
)

component_dep = declare_dependency(
  link_with: component_lib,
  include_directories: [component_internal_inc],
  dependencies: [config_dep, sasos_dep]
)

combined_dependencies += [component_dep]
all_inc += component_internal_inc
